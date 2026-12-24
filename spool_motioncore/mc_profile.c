// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_profile.c - the console's copy of BearCAM's machine profile, and the spool's
  settings that came after its own block was full. Included at the end of mc_spool.c (one translation unit).

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).

  The console never uses the profile: it stores it and hands it back. Two parts:
  - in the settings store (EEPROM): the dynamics sets as an opaque blob, and the profile's fingerprint (its id, the
    first 8 bytes of its SHA-256, when it last changed, the machine's name), so BearCAM knows the machine and sees an
    older or newer copy;
  - on the SD card: the whole profile, /bearcam/machine-profile.json (written by BearCAM, again on a fresh card).

  $MCP                               [MCP:E|<uid>|<hash>|<time>|<setsbytes>|<setscrc32>|<name64>] then [MCP:ES|<offset>|
                                     <base64>] per 120 bytes of the blob, or [MCP:E|none]; [MCP:F|<bytes>|<crc32>],
                                     [MCP:F|none] (no file: a fresh card), [MCP:F|nocard] or [MCP:F|busy] (a job runs
                                     and the file was not read since start); ok
  $MCP=ES <offset> <base64>          stage up to 120 bytes of the sets blob at offset (at most 240 in all)
  $MCP=E <uid> <hash> <time> <setsbytes> <setscrc32> <name64>    check the staged blob, store all in one write
  $MCP=ECLEAR                        forget it
  $MCP=FW <offset> <base64>          up to 120 bytes into the temporary file, in order from 0 (at most 64 KB)
  $MCP=FEND <bytes> <crc32>          check the temporary file, then it replaces the profile file
  $MCP=FR <offset>                   [MCP:FR|<offset>|<base64>]: up to 120 bytes (empty past the end)
  $MCP=FDEL                          forget the file

  uid and hash are 16 hex digits, time unix seconds (UTC), crc32 the IEEE one (zlib's) in hex; name64 the machine's
  name, up to 47 bytes of UTF-8, in base64: never raw on the line, as grblHAL takes bytes 0x80-0xBF wherever they come
  as realtime commands (overrides and the like), so a UTF-8 name would lose its letters and could change an override
  (found on the bench: an "e acute" in the name). Every write is refused while a spool job runs or grblHAL is not idle
  (error:8): the
  card's file system shares the card and its bus with the spool.

  $798, lift at an M0/M1 stop as at a pause (off by default: the spindle and coolant stop, the tool stays where the
  program put it).
  $797, the probe's tool number (0: none): while it is loaded the spindle stays off.

  $799, seconds a job that waits for records stands in the cut before it pauses (5; 0: for ever), and $778, mm it lifts
  then (2; 0: not); $779, on boards with rotary axes, is in the spool's block.

  The block is allocated by mc_spool_late_init(), called after every other plugin's settings (plugins_init.h), so no
  block stored before it moves.
*/

#define MCP_SETS_MAX 240
#define MCP_NAME_MAX 47
#define MCP_CHUNK 120
#define MCP_FILE_MAX 65536u
#define MCP_MAGIC 0x3150434Du       // "MCP1"
#define MCS_SETTING_PROBE_TOOL 797
#define MCS_SETTING_M0_LIFT 798
#define MCS_SETTING_LINK_S 799
#define MCS_SETTING_LINK_LIFT 778       // ($780-$799 are full: mc_spool.c)
#define LINK_S_DEFAULT 5
#define LINK_LIFT_DEFAULT 2

typedef struct {
    uint32_t probe_tool;            // $797
    bool m0_lift;                   // $798: lift at an M0/M1 stop as at a pause (off: the tool stays where it is)
    uint8_t link_s;                 // $799: seconds without records before a waiting job pauses (0: never)
    uint8_t link_lift;              // $778: mm it lifts then (0: not)
    bool link_set;                  // these two are set: 0 in a save before they existed (then the defaults). The three
                                    // are in what was padding, so the block's size and the profile in it stay
    uint32_t magic;                 // MCP_MAGIC: a profile is stored
    char uid[17], hash[17];
    uint32_t time;
    uint32_t sets_crc;
    uint16_t sets_len;
    uint8_t sets[MCP_SETS_MAX];
    char name[MCP_NAME_MAX + 1];
} mcs_late_t;

_Static_assert(offsetof(mcs_late_t, magic) == 8, "the late settings keep their places");

static mcs_late_t late = { .probe_tool = 99, .link_s = LINK_S_DEFAULT, .link_lift = LINK_LIFT_DEFAULT, .link_set = true };
static nvs_address_t late_nvs;
static uint8_t mcp_stage[MCP_SETS_MAX];
static uint16_t mcp_stage_len;
static struct {
    bool known;                     // the file was read since start (or written): its size and crc below
    bool present;
    uint32_t bytes, crc;
} mcp_file;

static uint32_t mcp_probe_tool (void) { return late.probe_tool; }
static bool mcp_m0_lift (void) { return late.m0_lift; }
static uint32_t mcp_link_s (void) { return late.link_s; }
static uint32_t mcp_link_lift (void) { return late.link_lift; }

static void link_defaults (void)
{
    late.link_s = LINK_S_DEFAULT;
    late.link_lift = LINK_LIFT_DEFAULT;
    late.link_set = true;
}

// ---- the settings block ----

static void late_save (void)
{
    if(late_nvs)
        hal.nvs.memcpy_to_nvs(late_nvs, (uint8_t *)&late, sizeof(late), true);
}

static void late_restore (void)
{
    memset(&late, 0, sizeof(late));
    late.probe_tool = 99;
    link_defaults();
    late_save();
}

static void late_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&late, late_nvs, sizeof(late), true) != NVS_TransferResult_OK)
        late_restore();
    if(!late.link_set)
        link_defaults();
    late.uid[16] = late.hash[16] = late.name[MCP_NAME_MAX] = '\0';
    if(late.sets_len > MCP_SETS_MAX)
        late.magic = 0;
}

static const setting_detail_t late_settings[] = {
    { MCS_SETTING_PROBE_TOOL, Group_General, "Spool: the probe's tool number (spindle locked off)", NULL, Format_Integer,
      "##0", "0", "999", Setting_NonCore, &late.probe_tool },
    { MCS_SETTING_M0_LIFT, Group_General, "Spool: lift at M0/M1 as at a pause", NULL, Format_Bool, NULL, NULL, NULL,
      Setting_NonCore, &late.m0_lift },
    { MCS_SETTING_LINK_S, Group_General, "Spool: pause after no records for", "s, 0: never", Format_Int8, "##0", "0", "250",
      Setting_NonCore, &late.link_s },
    { MCS_SETTING_LINK_LIFT, Group_General, "Spool: lift at that pause", "mm, 0: none", Format_Int8, "##0", "0", "200",
      Setting_NonCore, &late.link_lift }
};

static setting_details_t late_details = {
    .settings = late_settings,
    .n_settings = sizeof(late_settings) / sizeof(setting_detail_t),
    .save = late_save,
    .load = late_load,
    .restore = late_restore
};

void mc_spool_late_init (void)
{
    if((late_nvs = nvs_alloc(sizeof(late))))
        settings_register(&late_details);
}

// ---- helpers ----

static uint32_t crc32_more (uint32_t crc, const uint8_t *p, size_t n)  // zlib's crc32(crc, p, n)
{
    uint32_t c = ~crc;

    while(n--) {
        c ^= *p++;
        for(int k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }

    return ~c;
}

static void b64_encode (const uint8_t *in, int n, char *out)
{
    static const char tab[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    int o = 0;

    for(int i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)in[i] << 16 | (i + 1 < n ? (uint32_t)in[i + 1] << 8 : 0) | (i + 2 < n ? in[i + 2] : 0);
        out[o++] = tab[v >> 18 & 63];
        out[o++] = tab[v >> 12 & 63];
        out[o++] = i + 1 < n ? tab[v >> 6 & 63] : '=';
        out[o++] = i + 2 < n ? tab[v & 63] : '=';
    }
    out[o] = '\0';
}

// A decimal or hex number and the spaces after it; false when there is none.
static bool mcp_num (char **s, uint32_t *v, int base)
{
    char *e;
    unsigned long x = strtoul(*s, &e, base);

    if(e == *s)
        return false;
    *v = (uint32_t)x;
    while(*e == ' ')
        e++;
    *s = e;

    return true;
}

static bool mcp_hex16 (char **s, char *out)
{
    char *p = *s;

    for(int i = 0; i < 16; i++)
        if(!((p[i] >= '0' && p[i] <= '9') || (p[i] >= 'a' && p[i] <= 'f') || (p[i] >= 'A' && p[i] <= 'F')))
            return false;
    if(p[16] != ' ')
        return false;
    memcpy(out, p, 16);
    out[16] = '\0';
    p += 16;
    while(*p == ' ')
        p++;
    *s = p;

    return true;
}

// ---- the file ----

#if MCS_STORE_SD

#include "sdcard/sdcard.h"

#define MCP_DIR "/bearcam"
#define MCP_FILE MCP_DIR "/machine-profile.json"
#define MCP_TMP MCP_DIR "/machine-profile.tmp"

static bool mcp_card (void) { return sdcard_getfs() != NULL; }

// Size and crc of a file; false if it is not there.
static bool mcp_file_sum (const char *path, uint32_t *bytes, uint32_t *crc)
{
    FIL f;
    uint8_t b[128];
    UINT got;
    uint32_t c = 0;

    if(f_open(&f, path, FA_READ) != FR_OK)
        return false;
    *bytes = (uint32_t)f_size(&f);
    while(f_read(&f, b, sizeof(b), &got) == FR_OK && got)
        c = crc32_more(c, b, got);
    f_close(&f);
    *crc = c;

    return true;
}

static bool mcp_write_at (uint32_t off, const uint8_t *p, int n)
{
    FIL f;
    UINT put = 0;
    bool ok;

    if(off == 0) {
        f_mkdir(MCP_DIR);                                   // FR_EXIST when it is there already
        ok = f_open(&f, MCP_TMP, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK;
    } else
        ok = f_open(&f, MCP_TMP, FA_OPEN_EXISTING | FA_WRITE) == FR_OK;
    if(!ok)
        return false;
    ok = (uint32_t)f_size(&f) == off && f_lseek(&f, off) == FR_OK && f_write(&f, p, (UINT)n, &put) == FR_OK &&
         put == (UINT)n;
    f_close(&f);

    return ok;
}

static int mcp_read_at (uint32_t off, uint8_t *p, int n)    // bytes read, -1 if no file
{
    FIL f;
    UINT got = 0;

    if(f_open(&f, MCP_FILE, FA_READ) != FR_OK)
        return -1;
    if(off < (uint32_t)f_size(&f) && f_lseek(&f, off) == FR_OK)
        f_read(&f, p, (UINT)n, &got);
    f_close(&f);

    return (int)got;
}

static bool mcp_commit (void)
{
    f_unlink(MCP_FILE);
    return f_rename(MCP_TMP, MCP_FILE) == FR_OK;
}

static void mcp_delete (void)
{
    f_unlink(MCP_FILE);
    f_unlink(MCP_TMP);
}

#else

static bool mcp_card (void) { return false; }
static bool mcp_file_sum (const char *path, uint32_t *bytes, uint32_t *crc) { (void)path; (void)bytes; (void)crc; return false; }
static bool mcp_write_at (uint32_t off, const uint8_t *p, int n) { (void)off; (void)p; (void)n; return false; }
static int mcp_read_at (uint32_t off, uint8_t *p, int n) { (void)off; (void)p; (void)n; return -1; }
static bool mcp_commit (void) { return false; }
static void mcp_delete (void) {}
#define MCP_FILE ""
#define MCP_TMP ""

#endif

// ---- the command ----

static bool mcp_may_write (void)
{
    return mcs.phase != Mcs_Run && state_get() == STATE_IDLE;
}

static void mcp_line (const char *s)
{
    hal.stream.write(s);
    hal.stream.write(ASCII_EOL);
}

static void mcp_report (void)
{
    static char line[280];
    static char b64[MCP_CHUNK / 3 * 4 + 8];

    if(late.magic == MCP_MAGIC) {
        b64_encode((const uint8_t *)late.name, (int)strlen(late.name), b64);
        snprintf(line, sizeof(line), "[MCP:E|%s|%s|%lu|%u|%08lx|%s]", late.uid, late.hash, (unsigned long)late.time,
                 (unsigned)late.sets_len, (unsigned long)late.sets_crc, b64);
        mcp_line(line);
        for(int off = 0; off < late.sets_len; off += MCP_CHUNK) {
            int n = late.sets_len - off < MCP_CHUNK ? late.sets_len - off : MCP_CHUNK;
            b64_encode(late.sets + off, n, b64);
            snprintf(line, sizeof(line), "[MCP:ES|%d|%s]", off, b64);
            mcp_line(line);
        }
    } else
        mcp_line("[MCP:E|none]");

    if(!mcp_card())
        mcp_line("[MCP:F|nocard]");
    else {
        if(!mcp_file.known && mcp_may_write()) {        // the card is read only when no job runs
            mcp_file.present = mcp_file_sum(MCP_FILE, &mcp_file.bytes, &mcp_file.crc);
            mcp_file.known = true;
        }
        if(!mcp_file.known)
            mcp_line("[MCP:F|busy]");
        else if(!mcp_file.present)
            mcp_line("[MCP:F|none]");
        else {
            snprintf(line, sizeof(line), "[MCP:F|%lu|%08lx]", (unsigned long)mcp_file.bytes, (unsigned long)mcp_file.crc);
            mcp_line(line);
        }
    }
}

static status_code_t mcp_refused (const char *why)
{
    static char line[100];

    snprintf(line, sizeof(line), "[MSG:MCP: %s]", why);
    mcp_line(line);

    return Status_InvalidStatement;
}

// arg: what follows "MCP" ("" or "=...").
static status_code_t mcp_command (char *arg)
{
    uint8_t blob[MCP_CHUNK + 4];

    if(!*arg) {
        mcp_report();
        return Status_OK;
    }
    if(*arg++ != '=')
        return Status_InvalidStatement;
    if(strncmp(arg, "FR", 2) && !mcp_may_write()) {
        mcp_line("[MSG:MCP: not while a job runs]");
        return Status_IdleError;                        // error:8
    }

    if(!strncmp(arg, "ES ", 3)) {
        char *s = arg + 3;
        uint32_t off;
        if(!mcp_num(&s, &off, 10))
            return mcp_refused("ES <offset> <base64>");
        int n = b64_decode(s, blob, MCP_CHUNK);
        if(n < 0 || off + (uint32_t)n > MCP_SETS_MAX)
            return mcp_refused("the sets blob: bad base64, or past 240 bytes");
        if(off == 0)
            mcp_stage_len = 0;
        if(off != mcp_stage_len)
            return mcp_refused("ES out of order");
        memcpy(mcp_stage + off, blob, (size_t)n);
        mcp_stage_len = (uint16_t)(off + (uint32_t)n);
        return Status_OK;
    }
    if(!strncmp(arg, "E ", 2)) {
        char *s = arg + 2;
        char uid[17], hash[17];
        uint32_t t, bytes, crc;
        if(!mcp_hex16(&s, uid) || !mcp_hex16(&s, hash) || !mcp_num(&s, &t, 10) || !mcp_num(&s, &bytes, 10) ||
           !mcp_num(&s, &crc, 16))
            return mcp_refused("E <uid> <hash> <time> <setsbytes> <setscrc32> <name64>");
        if(bytes != mcp_stage_len || crc32_more(0, mcp_stage, bytes) != crc)
            return mcp_refused("the staged sets blob does not match its length and crc32");
        char nm[MCP_NAME_MAX + 1];
        int nn = b64_decode(s, (uint8_t *)nm, MCP_NAME_MAX);
        if(nn < 0)
            return mcp_refused("the name: bad base64, or longer than 47 bytes");
        nm[nn] = '\0';
        memcpy(late.uid, uid, sizeof(uid));
        memcpy(late.hash, hash, sizeof(hash));
        late.time = t;
        late.sets_len = (uint16_t)bytes;
        late.sets_crc = crc;
        memcpy(late.sets, mcp_stage, bytes);
        memset(late.name, 0, sizeof(late.name));
        memcpy(late.name, nm, (size_t)nn);
        late.magic = MCP_MAGIC;
        late_save();
        return Status_OK;
    }
    if(!strcmp(arg, "ECLEAR")) {
        late.magic = 0;
        late_save();
        return Status_OK;
    }

    if(!mcp_card())
        return mcp_refused("no SD card with a file system");

    if(!strncmp(arg, "FW ", 3)) {
        char *s = arg + 3;
        uint32_t off;
        if(!mcp_num(&s, &off, 10))
            return mcp_refused("FW <offset> <base64>");
        int n = b64_decode(s, blob, MCP_CHUNK);
        if(n < 0 || off + (uint32_t)n > MCP_FILE_MAX)
            return mcp_refused("the file: bad base64, or past 64 KB");
        if(!mcp_write_at(off, blob, n))
            return mcp_refused("FW: not written (out of order, or the card refused)");
        return Status_OK;
    }
    if(!strncmp(arg, "FEND ", 5)) {
        char *s = arg + 5;
        uint32_t bytes, crc, have_bytes = 0, have_crc = 0;
        if(!mcp_num(&s, &bytes, 10) || !mcp_num(&s, &crc, 16))
            return mcp_refused("FEND <bytes> <crc32>");
        if(!mcp_file_sum(MCP_TMP, &have_bytes, &have_crc) || have_bytes != bytes || have_crc != crc)
            return mcp_refused("the file written does not match its length and crc32");
        if(!mcp_commit())
            return mcp_refused("the file could not replace the old one");
        mcp_file.known = mcp_file.present = true;
        mcp_file.bytes = bytes;
        mcp_file.crc = crc;
        return Status_OK;
    }
    if(!strncmp(arg, "FR ", 3)) {
        static char line[MCP_CHUNK / 3 * 4 + 40];
        char *s = arg + 3;
        uint32_t off;
        if(!mcp_num(&s, &off, 10))
            return mcp_refused("FR <offset>");
        if(!mcp_may_write())                                // reading the card would stall a running job's reads
            return mcp_refused("FR: not while a job runs");
        int n = mcp_read_at(off, blob, MCP_CHUNK);
        if(n < 0)
            return mcp_refused("no profile file");
        snprintf(line, sizeof(line), "[MCP:FR|%lu|", (unsigned long)off);
        b64_encode(blob, n, line + strlen(line));
        strcat(line, "]");
        mcp_line(line);
        return Status_OK;
    }
    if(!strcmp(arg, "FDEL")) {
        mcp_delete();
        mcp_file.known = true;
        mcp_file.present = false;
        return Status_OK;
    }

    return Status_InvalidStatement;
}
