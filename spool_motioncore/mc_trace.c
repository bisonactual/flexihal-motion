// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_trace.c - the tick trace:
  every 1 ms motioncore tick recorded to the SD card while a trace runs, to look at afterwards. Off by default;
  MC_TRACE_ENABLE=1 builds it in.
  Included at the end of mc_spool.c (one translation unit with the adapter, whose tick calls trace_tick()).

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).

  Where: the spool file's last 32 MB before its guard (mc_spool_sd_trace_region()), raw sectors through the spool's
  own non-blocking SD driver as its lowest-priority work (mcs_sd_side): a FatFs write would block the foreground for
  as long as the card is busy (up to ~60 ms measured), longer ththe stepper's lead. Sector 0 is a header (the axes'
  settings, the run, the counts), the records follow from sector 1, 16 to a sector. A RAM ring of 8 sectors (128 ms)
  sits between the tick and the card: when the card cannot keep up the ticks are dropped and counted (an event
  record says how many), never waited for. The trace stops itself when its region is full (about 17 minutes).

  A record, 32 bytes, little-endian:
    uint32 t        the tick, ms since the trace began; bit 31 set: an event record (below)
    int32 cmd[3]    the commanded position, steps (X, Y, Z: the tool's, backlash not included)
    float v, a, j   the path's speed (mm/s), acceleration (mm/s^2) and jerk (mm/s^3), as motioncore planned them
    uint16 rec      the spool record executing (its low 16 bits; 0: none)
    uint8 lead      segments queued ahead of the stepper
    uint8 flags     TRF_*: a hold, probing, single block holding, paused, a backlash ramp running
  An event record: t | 0x80000000, cmd[0] the event (TRE_*), cmd[1] and cmd[2] its values, v a j the machine
  position (sys.position, steps, as floats), rec lead flags as for a tick.

  $MCS=TRACE=ON | OFF | MARK[=n]     start (a new run), stop, a mark (the accelerometer's tap is one)
  $MCS=TRACE                          [MCTRACE:on|run|ticks|sectors|drops|lba|region]
  $MCS=TRACEDUMP=<sector>,<n>        n (1-8) raw sectors of the region, [MCTR:<sector>|<base64>] each (at rest)

  It holds 6,000 B of RAM, running or not, which is why it is off by default. A five-axis A7 build has no room for it,
  and it records X, Y and Z only. Its share of the spool file stays reserved either way.
*/

#ifndef MC_TRACE_ENABLE
#define MC_TRACE_ENABLE 0
#endif

#if MCS_STORE_SD && MC_TRACE_ENABLE

#include "sd_spi.h"

#define TR_MAGIC 0x31435254u        // "TRC1"
#define TR_RING 8                   // sectors of RAM between the tick and the card
#define TR_PER (SD_SECTOR / 32)     // records a sector

#define TRF_HOLD 0x01
#define TRF_PROBING 0x02
#define TRF_SINGLE 0x04
#define TRF_PAUSED 0x08
#define TRF_BACKLASH 0x10

enum { TRE_START = 1, TRE_STOP, TRE_MARK, TRE_STATE, TRE_PAUSE, TRE_PROBE, TRE_UNDERRUN, TRE_BACKLASH, TRE_DROPS,
       TRE_JOB, TRE_OUTPUT };       // TRE_OUTPUT: aux output 0 changed (v1 0, v2 its state; the event's v the stepper's X)

// Bench builds: aux output 0's pin as driven (mc_bench_a7.c), sampled each tick: where an output really switched.
extern bool mc_bench_out0 (void) __attribute__((weak));

typedef struct {
    uint32_t t;
    int32_t cmd[3];
    float v, a, j;
    uint16_t rec;
    uint8_t lead, flags;
} tr_rec_t;

_Static_assert(sizeof(tr_rec_t) == 32, "a trace record is 32 bytes");

typedef struct {
    uint32_t magic, version, rec_size, run;
    uint32_t started_ms;            // grblHAL's clock when the run began
    uint32_t ticks, sectors, drops; // at the stop (0 while running)
    float steps_per_mm[3], max_rate[3], acceleration[3], jerk[3], backlash[3];   // mm/min, mm/s^2, mm/s^3, mm
    uint32_t stamp;                 // the limits stamp
    char note[64];
} tr_head_t;

static struct {
    bool on;
    uint32_t lba0, region;          // the region (sector 0 the header)
    uint32_t run;
    uint32_t t0;                    // motioncore's tick count when the run began
    uint32_t ticks, drops, drops_told;
    uint32_t written;               // record sectors on the card (sector 1 + written is the next)
    uint8_t ring[TR_RING][SD_SECTOR];
    uint32_t head, tail;            // sectors: head is being filled, tail..head-1 are full and waiting
    uint16_t fill;                  // records in the head sector
    bool head_due;                  // the header sector is to be written (at the start and at the stop)
    bool stopping;                  // flush the part-filled sector, then the header
    uint8_t hbuf[SD_SECTOR];
    bool in_flight;                 // a sector given to the store
    uint8_t last_state, last_pz, last_probing, last_out0;
    uint32_t last_underruns;
} tr;

static uint32_t mc_ms (void) { return hal.get_elapsed_ticks ? hal.get_elapsed_ticks() : 0; }

static void tr_put (const tr_rec_t *r)
{
    if(!tr.on || tr.stopping)
        return;
    if(tr.head - tr.tail >= TR_RING) {          // the card is behind: drop it
        tr.drops++;
        return;
    }
    memcpy(&tr.ring[tr.head % TR_RING][tr.fill * 32], r, 32);
    if(++tr.fill == TR_PER) {
        tr.fill = 0;
        tr.head++;
    }
}

static uint8_t tr_flags (void)
{
    uint8_t f = 0;
    sys_state_t s = state_get();

    if(s == STATE_HOLD)
        f |= TRF_HOLD;
    if(sys.probing_state == Probing_Active)
        f |= TRF_PROBING;
    if(mcs.sb_hold)
        f |= TRF_SINGLE;
    if(pz.state != Pause_None)
        f |= TRF_PAUSED;
    for(uint_fast8_t i = 0; i < 3; i++)
        if(bl.n[i])
            f |= TRF_BACKLASH;
    return f;
}

static void tr_event (int32_t type, int32_t v1, int32_t v2)
{
    tr_rec_t r;

    if(!tr.on)
        return;
    r.t = (st.ticks - tr.t0) | 0x80000000u;
    r.cmd[0] = type;
    r.cmd[1] = v1;
    r.cmd[2] = v2;
    r.v = (float)sys.position[0];
    r.a = (float)sys.position[1];
    r.j = (float)sys.position[2];
    r.rec = (uint16_t)(mcs.phase == Mcs_Run ? mcs.retired + 1 : 0);
    r.lead = (uint8_t)((SEGMENT_BUFFER_SIZE - 1) - st_timed_room());
    r.flags = tr_flags();
    tr_put(&r);
}

// From the adapter's tick, after its segments: one record a tick, and the events seen since the last.
static void trace_tick (const int32_t *target, const mc_sample *smp)
{
    if(!tr.on)
        return;
    tr.ticks++;
    if(mc_bench_out0) {
        uint8_t o = mc_bench_out0();
        if(o != tr.last_out0) {
            tr.last_out0 = o;
            tr_event(TRE_OUTPUT, 0, o);
        }
    }

    tr_rec_t r;
    r.t = st.ticks - tr.t0;
    for(uint_fast8_t i = 0; i < 3; i++)
        r.cmd[i] = target[i];
    r.v = (float)smp->v;
    r.a = (float)smp->a;
    r.j = (float)smp->j;
    r.rec = (uint16_t)(mcs.phase == Mcs_Run ? mcs.retired + 1 : 0);
    r.lead = (uint8_t)((SEGMENT_BUFFER_SIZE - 1) - st_timed_room());
    r.flags = tr_flags();
    tr_put(&r);

    uint8_t s = (uint8_t)state_get();
    if(s != tr.last_state) {
        tr.last_state = s;
        tr_event(TRE_STATE, s, 0);
    }
    if((uint8_t)pz.state != tr.last_pz) {
        tr.last_pz = (uint8_t)pz.state;
        tr_event(TRE_PAUSE, pz.state, mcs.stop_by);
    }
    uint8_t p = sys.probing_state == Probing_Active;
    if(p != tr.last_probing) {
        tr.last_probing = p;
        tr_event(TRE_PROBE, p, sys.flags.probe_succeeded);
    }
    if(st.underruns != tr.last_underruns) {
        tr.last_underruns = st.underruns;
        tr_event(TRE_UNDERRUN, (int32_t)st.underruns, 0);
    }
    if(tr.drops != tr.drops_told && tr.head - tr.tail < TR_RING) {
        tr.drops_told = tr.drops;
        tr_event(TRE_DROPS, (int32_t)tr.drops, 0);
    }
    if(tr.written + (tr.head - tr.tail) + 2 >= tr.region) {    // the region is full: stop
        tr_event(TRE_STOP, 1, 0);
        tr.stopping = true;
    }
}

static void tr_head_fill (bool final)
{
    tr_head_t *h = (tr_head_t *)tr.hbuf;

    memset(tr.hbuf, 0, sizeof(tr.hbuf));
    h->magic = TR_MAGIC;
    h->version = 1;
    h->rec_size = 32;
    h->run = tr.run;
    h->started_ms = mc_ms();
    if(final) {
        h->ticks = tr.ticks;
        h->sectors = tr.written;
        h->drops = tr.drops;
    }
    for(uint_fast8_t i = 0; i < 3; i++) {
        h->steps_per_mm[i] = settings.axis[i].steps_per_mm;
        h->max_rate[i] = settings.axis[i].max_rate;
        h->acceleration[i] = settings.axis[i].acceleration / 3600.0f;
        h->jerk[i] = settings.axis[i].jerk / 216000.0f;
        h->backlash[i] = settings.axis[i].backlash;
    }
    h->stamp = limits_stamp();
    snprintf(h->note, sizeof(h->note), "spool-motioncore tick trace, 1 ms, 32-byte records from sector 1");
}

// The store's side stream: the header first when due, then the full sectors in order, then (stopping) the last
// part-filled sector and the header again.
static bool tr_side_next (uint32_t *lba, const uint8_t **buf)
{
    if(tr.in_flight || !tr.region)
        return false;
    if(tr.head_due) {
        *lba = tr.lba0;
        *buf = tr.hbuf;
        tr.in_flight = true;
        return true;
    }
    if(tr.tail == tr.head && tr.stopping && tr.fill) {      // the last part-filled sector, zeros after it
        memset(&tr.ring[tr.head % TR_RING][tr.fill * 32], 0, SD_SECTOR - tr.fill * 32);
        tr.fill = 0;
        tr.head++;
    }
    if(tr.tail != tr.head) {
        *lba = tr.lba0 + 1 + tr.written;
        *buf = tr.ring[tr.tail % TR_RING];
        tr.in_flight = true;
        return true;
    }
    if(tr.stopping) {                                       // all out: the header with the counts, then off
        tr.stopping = false;
        tr.on = false;
        tr_head_fill(true);
        tr.head_due = true;
    }
    return false;
}

static void tr_side_done (bool ok)
{
    tr.in_flight = false;
    if(!ok)
        return;                                             // the same sector again next time
    if(tr.head_due)
        tr.head_due = false;
    else {
        tr.tail++;
        tr.written++;
    }
}

static const char *trace_command (const char *a)
{
    static char line[100];

    if(!*a) {
        snprintf(line, sizeof(line), "[MCTRACE:%s|run=%lu|ticks=%lu|sectors=%lu|drops=%lu|lba=%lu|region=%lu]",
                 tr.on ? (tr.stopping ? "stopping" : "on") : "off", (unsigned long)tr.run, (unsigned long)tr.ticks,
                 (unsigned long)tr.written, (unsigned long)tr.drops, (unsigned long)tr.lba0, (unsigned long)tr.region);
        hal.stream.write(line);
        hal.stream.write(ASCII_EOL);
        return NULL;
    }
    if(!strcmp(a, "=ON")) {
        if(tr.on || tr.head_due || tr.in_flight)
            return "a trace is running or still being written";
        if(!(tr.region = mc_spool_sd_trace_region(&tr.lba0)))
            return "no SD card";
        memset(tr.ring, 0, sizeof(tr.ring));
        tr.run++;
        tr.t0 = st.ticks;
        tr.ticks = tr.drops = tr.drops_told = tr.written = tr.head = tr.tail = tr.fill = 0;
        tr.last_state = 0xFF;
        tr.last_pz = 0xFF;
        tr.last_probing = 0xFF;
        tr.last_underruns = st.underruns;
        tr_head_fill(false);
        tr.head_due = true;
        tr.stopping = false;
        mcs_sd_side(tr_side_next, tr_side_done);
        tr.on = true;
        tr_event(TRE_START, (int32_t)tr.run, 0);
        return NULL;
    }
    if(!strcmp(a, "=OFF")) {
        if(!tr.on)
            return "no trace running";
        tr_event(TRE_STOP, 0, 0);
        tr.stopping = true;
        return NULL;
    }
    if(!strncmp(a, "=MARK", 5)) {
        if(!tr.on)
            return "no trace running";
        tr_event(TRE_MARK, a[5] == '=' ? (int32_t)strtol(a + 6, NULL, 10) : 0, 0);
        return NULL;
    }
    return "TRACE=ON, OFF or MARK[=n]";
}

// $MCS=TRACEDUMP=<sector>,<n>: raw sectors of the region over the link, at rest (the card read here and now).
static const char *trace_dump (const char *a)
{
    static uint8_t buf[SD_SECTOR];
    static char line[SD_SECTOR / 3 * 4 + 40];
    char *e;
    uint32_t first = (uint32_t)strtoul(a, &e, 10), n = *e == ',' ? (uint32_t)strtoul(e + 1, NULL, 10) : 1;
    uint32_t lba0, region = mc_spool_sd_trace_region(&lba0);

    if(!region)
        return "no SD card";
    if(tr.on || tr.head_due || tr.in_flight || mcs.phase == Mcs_Run || state_get() != STATE_IDLE)
        return "not while a trace or a job runs";
    if(n < 1 || n > 8 || first + n > region)
        return "TRACEDUMP=<sector>,<1-8> inside the region";
    while(sd_running())
        sd_poll();
    for(uint32_t k = 0; k < n; k++) {
        if(!sd_start_read(lba0 + first + k, buf, 1))
            return "the card is busy";
        while(sd_running())
            sd_poll();
        if(sd_error() != SD_OK)
            return "the card read failed";
        int o = snprintf(line, sizeof(line), "[MCTR:%lu|", (unsigned long)(first + k));
        b64_encode(buf, SD_SECTOR, line + o);
        strcat(line, "]");
        hal.stream.write(line);
        hal.stream.write(ASCII_EOL);
    }
    return NULL;
}

#else

static void trace_tick (const int32_t *target, const mc_sample *smp) { (void)target; (void)smp; }
static void tr_event (int32_t type, int32_t v1, int32_t v2) { (void)type; (void)v1; (void)v2; }
#define TRE_BACKLASH 8
#define TRE_JOB 10

#if MCS_STORE_SD
static const char *trace_command (const char *a) { (void)a; return "the trace isn't in this build (MC_TRACE_ENABLE)"; }
static const char *trace_dump (const char *a) { return trace_command(a); }
#endif

#endif
