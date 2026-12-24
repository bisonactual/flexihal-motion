// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_spool.c - the spool path: FIX64 records feeding motioncore

  BearCAM (or BearSender) writes the job as 64-byte records into the console's spool; this module reads them in
  order and hands motioncore their pieces through the adapter's piece source (mc_adapter.h): lines and arcs with
  their own limits, ceilings, programmed speed, override class and junction pinch, already planned on the PC.
  grblHAL's parser and planner are not involved; feed hold, cycle start, overrides and reset work as on the
  G-code path (they act on motioncore).

  Commands ride the text stream (grblHAL upper-cases and strips spaces up to the first '='):
    $MCS=CLEAR              empty the spool
    $MCS=W <seq> <base64>   store records seq, seq+1, ... (1 or 2 per line), each checked by its own crc32
    $MCS=RUN                check the header's limits stamp against this controller's settings, then run
    $MCS=PAUSE              stop the job, lift, spindle off; jog and inspect (below)
    $MCS=TOOL               during a pause: a tool is being changed, take its new length
    $MCS=RESUME [SKIP]      during a pause: warm up (unless SKIP), spindle on, go back, carry on
    $MCS=STOP               during a pause: end the job there
    $MCS=CONT               during a pause: the rest of the job comes as a new spool (header MCS_HDR_CONTINUES) from
                            the stop point it answers with; $MCS=RESUME then runs it
    $MCS=CARDTEST           the SD card's check again, nothing stored (the A7's SD store)
    $MCS                    state: stored, read, retired, phase, stamp, pause, stale, cont
  It sends, unasked: [MCS:CHANGED|record|mpos|wco|g5x|tlo|stale] when an offset changes during a job (any change:
  a work offset changed pauses the job, the rest of its spool stale until BearCAM sends the rest).
  The stamp is the crc32 of "<spm>,<rate>,<accel>,<jerk>;" per axis, each "%.3f" in the
  units $$ reports: the curve speeds on the spool were computed from those limits, so a spool built against other
  limits is refused and the PC must rebuild it.

  The store: with MCS_STORE_SD (the A7) the records live in a raw-sector region of the uFlexiNET's SD card through the
  spool's own driver (sd_spi.c, mcs_store_sd.c, mc_spool_sd.c): written a sector at a time as they come, read back
  through an 8 KB RAM window. Other builds keep them in RAM. Records already written are not rewritten.

  Non-motion records: spindle, coolant, dwell and tool change run at their point on the path. The
  reader feeds nothing after one, so motioncore plans a stop at its point; at rest the record runs through
  grblHAL's own parser as the block it stands for (M3/M4/M5 S, M7/M8/M9, G4 P, M6 T), and the job goes on. A
  spindle or coolant record that changes nothing is passed over without a stop. A tool change is handed over:
  grblHAL's planner feeds motioncore again while grblHAL changes the tool in whatever form the machine has, and
  when grblHAL is idle again the job waits for the operator's $MCS=RESUME, which brings the machine back to the tool
  change's point and takes a new tool length (a typed one too: it runs only after the tool change); with $788 (the
  tool changes are automatic) it goes on at once from where the machine is, taking a new tool length as a shift in Z
  when the spool's tool block allows it (below) and pausing when it doesn't.

  The tool: the header and each tool change record may carry a tool block
  (spool_fmt.h, mcs_tool_t): the tool length offset the stretch was computed with, the differences the PC's clearance
  check accepts and the stretch's Z range. On a vertical spindle (3-axis, or a trunnion) a tool length difference
  moves every point of the path by the same amount in Z and changes nothing else, so the rest of the stretch is
  shifted by it as it is read: at RUN, at a tool change, and at a resume after "doing tool change". Outside the
  accepted range, or when the shifted Z range would leave the travel, the job pauses at the tool change instead.

  Pause, inspect and resume: $MCS=PAUSE stops the job with a feed hold (a planned stop within the
  jerk limits), throws away what motioncore had queued, notes the record it stopped in and how far along it, lifts
  the tool straight up to machine Z -$780 (a straight lift is safe for any tool that is not undercutting; an
  undercutting tool, MCS_TOOL_NO_LIFT, is not lifted) and stops the spindle and coolant. grblHAL has
  the machine meanwhile: jogs and typed moves run as grblHAL's; the spindle stays off. $MCS=TOOL says a tool is being
  changed (its new length is then taken as a shift). $MCS=RESUME never starts on its own: the warm-up if the spindle
  has been off long enough ($784-$787; $MCS=RESUME SKIP skips it), the spindle at the job's speed and direction, a
  wait ($783), the coolant, then back automatically: up to the lift height, across to the stop point, down to $781
  above it, the last of it at $782; then the job goes on from the stop point, the interrupted record's rest first.

  The records stop coming (a lost link, a PC asleep): a job at rest that has run all it
  has and waits for more goes on by itself when they come within $799 seconds (5; 0: waits for ever). After that it is a
  pause like the others, but with a small lift: $778 mm (2; 0: none) along the tool, then the spindle and coolant off.
  $MCS=RESUME goes straight back down when the machine still is over the stop point, by way of the lift height otherwise.

  The board has no kinematics: with rotary axes it takes +Z for the tool's direction only if $779 says so (the rotary
  axes turn the table, not the head). Else no stop within a job lifts the tool or comes back by way of a lift, this one
  or any other; $MCS=RESUME then wants the machine at the stop point, as with an undercutting tool.
  Two are left as they were: G88's hand retract, and the pause at a tool change's or a probe record's own point.

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).
*/

#if MC_ADAPTER_ENABLE

// Compiled as part of mc_adapter.c's translation unit (it includes this file), so the sim's CMake keeps its one
// adapter source.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "grbl/hal.h"
#include "grbl/machine_limits.h"
#include "grbl/gcode.h"
#include "grbl/nvs_buffer.h"
#include "grbl/planner.h"
#include "grbl/protocol.h"
#include "grbl/report.h"
#include "grbl/settings.h"
#include "grbl/state_machine.h"
#include "grbl/stepper.h"
#include "grbl/system.h"
#include "grbl/task.h"

#include "mc_adapter.h"
#include "spool_fmt.h"
#include "mc_axcurve.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Upstream's core (ffbb587, the sim's) runs the foreground tasks from a public task_execute(); Expatria's core fork
// (the A7's, build 20260225) keeps it private at the bottom of grbl.on_execute_realtime's chain, which
// protocol_execute_realtime() runs: there the A7 build sets MC_CORE_TASK_EXECUTE=0.
#ifndef MC_CORE_TASK_EXECUTE
#define MC_CORE_TASK_EXECUTE 1
#endif

// The parser's tool-change flag: in gc_state.flags in upstream's core (ffbb587, the sim's); a plain member of
// gc_state in Expatria's core fork f652cdb, where the A7 build sets MC_CORE_GC_FLAGS=0.
#ifndef MC_CORE_GC_FLAGS
#define MC_CORE_GC_FLAGS 1
#endif
#if MC_CORE_GC_FLAGS
#define GC_TOOL_CHANGE (gc_state.flags.tool_change)
#else
#define GC_TOOL_CHANGE (gc_state.tool_change)
#endif

#ifndef MCS_CAPACITY
#define MCS_CAPACITY 16384      // records in the sim's RAM store (1 MB)
#endif

typedef enum { Mcs_Idle = 0, Mcs_Run, Mcs_Done, Mcs_Error } mcs_phase_t;
static const char *const mcs_phase_name[] = { "IDLE", "RUN", "DONE", "ERROR" };

#if MCS_STORE_SD
#include "mcs_store_sd.h"
#include "mc_spool_sd.h"
#else
static mcs_record_t ram_store[MCS_CAPACITY];
#endif

// The store: record i is seq i + 1.
static bool store_get (uint32_t i, mcs_record_t *r);        // false: not readable (yet)
static bool store_put (const mcs_record_t *r);              // append; false: no room now
static void store_clear (void);
static void store_service (void);                           // the flash: finish, start, refill
static void store_seek (uint32_t i);                        // record i is to be read again (a pause rewinds)

static struct {
    uint32_t stored;            // records 1..stored are in the spool
    uint32_t read;              // records 1..read were handed on (or skipped)
    uint32_t retired;           // the last record whose piece was executed to its end
    mcs_phase_t phase;
    bool end_seen;              // the end record was read
    bool end_stored;            // the end record is in the spool: the job no longer needs the sender
    uint32_t stamp_spool, stamp_here;
    int64_t prev_nm[3];         // where the previous motion record ended (the next one starts there)
    int64_t prev_rot[MCS_ROTARY_AXES];  // its rotary ends, millionths of a degree (S5; 0 for axes the machine doesn't have)
    uint32_t n_rotary;          // rotary line records read
    float prev_exit;            // its junction pinch, handed on with the next piece
    const char *error;
    // A non-motion record (spindle, coolant, dwell, tool change) read on the path: nothing after it is fed, so
    // motioncore plans a stop at its point; at rest it runs, then the job goes on.
    struct {
        bool pending;           // read, waiting for the motion before it to finish
        bool handed;            // a tool change handed over to grblHAL, waiting for it to finish
        uint8_t kind;
        uint32_t seq, aux;
        float value;
        float tlo[N_AXIS];      // the tool length offset when a tool change was handed over
        mcs_tool_t tool;        // a tool change's tool block
        mcs_record_t rec;       // a probe record, whole
        bool macro, macro_end;  // a tool change handed over: a macro ran (an ATC's tc.macro), and it has ended
        uint8_t failed;         // the error that ended it (0: none)
        bool acted;             // grblHAL left IDLE for it or a macro ran: something was done
        uint32_t was;           // the tool loaded before
    } op;
    mcs_tool_t tool;            // the stretch running now (the header's, then each tool change's)
    bool tool_info;             // the header carries a tool block: every tool change record must too
    bool tools;                 // the header names the job's tools: the machine's tool table has their lengths
    int64_t shift_nm;           // Z shift applied to the records read: live tool length - the stretch's tlo
    uint32_t n_spindle, n_coolant, n_dwell, n_tool, n_unchanged;    // records run; spindle/coolant: no change
    uint32_t n_output;          // output records run
    uint8_t out_n, out_port[2]; // synchronised outputs (M62/M63) for the next motion record
    bool out_on[2];
    uint32_t n_probe;           // probe records run
    uint32_t n_contact;         // unexpected probe contacts on protected moves
    char why[80];               // an op's refusal, kept for $MCS
    bool stale;                 // the work offset changed since the start: the rest of the spool is not this job's
    bool cont;                  // $MCS=CONT: the spool being sent is the rest of the paused job
    float cont_tlo[N_AXIS];     // the tool length when $MCS=CONT gave the point the rest starts from; then the one
                                // $MCS=RESUME was accepted with (the approach and the Z shift are computed for it)
    uint32_t n_changed;         // [MCS:CHANGED] lines sent
    bool halting;               // the job ended while the machine moved: hold, then throw away motioncore's queue
    bool src_held;              // motioncore's source is the spool (grblHAL's planner is not feeding it)
    bool resync;                // given back with a jog waiting: the parser and planner learn the position after it
    bool sb_hold;               // single block: a line has been handed out, nothing more until $MCS=STEP
    uint8_t stop_by;            // why the job is stopped: Stop_* (the [MCS] word stop=)
    // S4: the spline span record being handed on (one span and its ceiling pieces), and a piece joined over span
    // records while it is gathered (MCS_SPLINE_JOINED)
    struct {
        bool open;              // read, not all handed
        bool sent;              // its geometry has gone to the adapter
        bool joined;            // its last piece goes on into the next record
        bool goes_on;           // MCS_FLAG_GOES_ON: the program line goes on in the next record (single block)
        uint32_t seq;
        uint8_t ovr;
        float v_prog, v_exit;
        int64_t p0[3], end[3];  // nm, machine (the stretch's Z shift in)
        double d[3][3];         // P1 - P0, P2 - P0, P3 - P0, mm
        double len;             // the sum of its pieces
        uint32_t n, next;       // pieces, the next to hand
        double done;            // mm of the span handed
        mcs_piece_t piece[2 * MCS_SPLINE_CONT];
        bool acc;               // a piece is being gathered
        mc_seg seg;
        uint32_t back;          // spans handed since the one it starts in
        double d0;              // where it starts in that span, mm
        double u0;              // the same as a part of that span's length (0..1)
        int32_t at[3];          // where the last piece handed ends, steps: the machine waits there, short of prev_nm,
                                // while a joined piece is gathered and its next record isn't here
        float v_join;
        uint32_t tag;
        uint32_t n_spans, n_pieces;   // handed this job (for $MCS)
    } spl;
    // S6: an axis curve (mc_axcurve.h) read and checked, its geometry handed to the adapter or not yet
    struct {
        bool job;               // the spool is version 2: it carries axis curves
        bool open;
        uint32_t seq;
        bool sent;
        uint8_t flags;
        uint32_t n;             // curves handed this job (for $MCS)
        // the curve a pause's rest was read from, as written: a second pause in that rest splits the same curve again
        // (the reader is curves ahead by then: only a new spool clears it)
        uint32_t rest_seq;
        double rest_u;          // where the rest started
        int64_t rest_p0[MCS_AXC_AXES], rest_shift;      // the whole curve's start, with the Z shift it had then
        mcs_axc_t c;
    } axc;
    // The arc or spline span that runs from a pause's stop point: paused again inside it, how far along it the machine
    // stopped and where it starts count from the record's own start, not from the first stop.
    struct {
        uint32_t seq;           // its record (0: none)
        double u;               // the part of its length already run when it was taken up again
        int64_t p0[3];          // a span: its own start, nm, with the Z shift it runs with
    } rest;
} mcs;

enum { Stop_None = 0, Stop_Operator, Stop_M0, Stop_M1, Stop_Single, Stop_Contact, Stop_Hand };
static const char *const mcs_stop_name[] = { "-", "OPERATOR", "M0", "M1", "SINGLE", "CONTACT", "HAND" };

static inline void spl_reset (void)
{
    mcs.spl.open = mcs.spl.acc = false;
    mcs.axc.open = false;
}

// What the spool's positions were computed against: the active work coordinate
// system and its offset, G92, the tool length. The spool's records are machine coordinates; a work offset changed
// during the job (a probe, G10, G92, a keypad macro) does not move them, so the rest of the job would be cut where
// the old offset put it. The board tells BearCAM ([MCS:CHANGED], on any change, whoever made it),
// pauses, and takes BearCAM's recomputed rest ($MCS=CONT).
typedef struct {
    uint32_t cs;                // the work coordinate system (G54 = 0 ...)
    float cs_xyz[N_AXIS];
    float g92[N_AXIS];
    float tlo[N_AXIS];
#ifdef ROTATION_ENABLE
    float rotation;             // grblHAL's coordinate system rotation, where built in
#endif
} mcs_offsets_t;

static mcs_offsets_t mcs_run_off;       // at the start (or the continuation's resume)
static mcs_offsets_t mcs_off_told;      // as last told to the sender

static bool mcs_in_op;          // an op runs: grblHAL's calls run the realtime hook again meanwhile

static void offsets_take (mcs_offsets_t *o)
{
    memset(o, 0, sizeof(*o));
    o->cs = (uint32_t)gc_state.modal.g5x_offset.id;
    memcpy(o->cs_xyz, gc_state.modal.g5x_offset.data.coord.values, sizeof(o->cs_xyz));
#ifdef ROTATION_ENABLE
    o->rotation = gc_state.modal.g5x_offset.data.rotation;
#endif
    memcpy(o->g92, gc_state.g92_offset.coord.values, sizeof(o->g92));
    memcpy(o->tlo, gc_state.modal.tool_length_offset, sizeof(o->tlo));
}

// The work offset alone (the tool length has its own handling: a Z shift the spool's tool blocks allow)
static bool offsets_work_differ (const mcs_offsets_t *a, const mcs_offsets_t *b)
{
    return a->cs != b->cs || memcmp(a->cs_xyz, b->cs_xyz, sizeof(a->cs_xyz)) || memcmp(a->g92, b->g92, sizeof(a->g92))
#ifdef ROTATION_ENABLE
           || a->rotation != b->rotation
#endif
           ;
}

// ---- pause --------------------------------------------------------------------------------

typedef enum { Pause_None = 0, Pause_Stopping, Pause_Lifting, Pause_Paused, Pause_Resuming } mcs_pause_state_t;
static const char *const mcs_pause_name[] = { "NONE", "STOPPING", "LIFTING", "PAUSED", "RESUMING" };

// The resume, in order : each step queues a G-code block through
// grblHAL's own queue (run between lines, as the Flight Recorder's retract does) and waits for it to have run.
typedef enum {
    Resume_Warm = 0,            // the warm-up steps: M3 S at each speed, then wait its time
    Resume_Spindle,             // the job's spindle state at the pause, then $783
    Resume_Flood, Resume_Mist,  // the job's coolant
    Resume_Up,                  // straight up to the lift height (if below it)
    Resume_Across,              // to the stop point's X Y at the lift height
    Resume_Down,                // rapid to $781 above the stop point
    Resume_Feed,                // the last of it at $782
    Resume_Arm                  // at the stop point: the job goes on
} mcs_resume_step_t;

#define MCS_WARM_STEPS 6

static struct {
    mcs_pause_state_t state;
    uint8_t step, sub;          // resume step; lift sub-step
    bool queued;                // a block is in grblHAL's queue for this step
    bool waiting;               // this step's wait (t) runs
    uint32_t t;                 // the wait's end, ms
    bool tool;                  // "doing tool change": take a new tool length at the resume
    bool at_tool_change;        // paused by a tool length refused at a tool change
    bool no_lift;               // the tool is undercutting: never lifted or brought back straight
    uint32_t seq;               // the record the machine stopped in (0: none, carry on from mcs.read)
    double u, sweep;            // how far along it the machine stopped (0..1); an arc's whole sweep
    bool span_ok;               // S4: stopped in a spline span whose start is known (span_p0)
    int64_t span_p0[3];
    bool axc_ok;                // S6: stopped in an axis curve, which starts at axc_p0 (with shift_at in Z)
    int64_t axc_p0[MCS_AXC_AXES];
    double arc_left;            // an arc: the part of its length its rest had when the machine stopped (1: all of it)
    int64_t stop_nm[3];         // where the job stopped, machine nm (with shift_at in Z)
    int64_t stop_rot[MCS_ROTARY_AXES];  // and its rotary axes, millionths of a degree
    int64_t shift_at;           // the Z shift then
    bool sp_on, sp_ccw;
    float rpm;
    uint8_t coolant;            // bit 0 flood, bit 1 mist
    float tlo[N_AXIS];          // the tool length offset at the pause
    int64_t shift_new;          // at the resume: the Z shift the rest of the stretch takes
    int64_t stop_z_new;         // at the resume: the stop point's Z with the tool length now set
    uint8_t warm_n, warm_i;
    float warm_rpm[MCS_WARM_STEPS];
    float warm_s[MCS_WARM_STEPS];
    bool skipped;               // the warm-up was due and the operator skipped it
    bool locked_msg;            // the spindle lock's message was sent
    bool skip_lift;             // an M0/M1 stop: the tool stays where the program put it (unless $798)
    bool link;                  // the records stopped coming: a small lift ($778) instead of the lift height
    bool dir_unknown;           // which way the tool points isn't known ($779): not lifted (no_lift is set too)
    bool hand;                  // G88's stop: the operator retracts by hand; RESUME goes on from where the machine is
    bool hand_at;               // its resume has taken the stop point (at rest, after the lift)
    uint32_t hand_seq;          // the stop record: the job goes on after it (not from the motion before it)
} pz;

// The settings (grblHAL's $780-$789, next to the Flight Recorder's $790-$794), and $778 and $779, $780-$799 being full:
// the last of 773-779, which grblHAL keeps for spindle offsets and doesn't use. (Its numbers for user plugins, 450-459,
// are the macro keys' on Expatria's boards.)
#define MCS_SETTING_LIFT        780
#define MCS_SETTING_CLEARANCE   781
#define MCS_SETTING_FEED        782
#define MCS_SETTING_SPINUP      783
#define MCS_SETTING_WARM_LONG_MIN 784
#define MCS_SETTING_WARM_LONG   785
#define MCS_SETTING_WARM_SHORT_MIN 786
#define MCS_SETTING_WARM_SHORT  787
#define MCS_SETTING_TC_AUTO     788
#define MCS_SETTING_FILE_MB     789
#define MCS_SETTING_TOOL_Z      779
#define MCS_WARM_TEXT 48

typedef struct {
    float lift;                 // mm below machine zero the tool is lifted to at a pause
    float clearance;            // mm above the stop point the approach rapids to
    float approach_feed;        // mm/min for the last of the approach
    float spinup;               // s to wait after the spindle starts at a resume (on top of grblHAL's own)
    float warm_long_min;        // minutes off before the long warm-up
    float warm_short_min;       // minutes off before the short one
    char warm_long[MCS_WARM_TEXT];  // "rpm:s,rpm:s,...", up to MCS_WARM_STEPS
    char warm_short[MCS_WARM_TEXT];
    bool tc_auto;               // the tool changes are automatic: the job goes on after one without a resume
    bool tool_z;                // the tool always points along Z: the rotary axes turn the table. In the padding, 0 (not
                                // known) from a save before it existed, as file_mb below
    uint16_t file_mb;           // the spool file on the SD card, MB (0, from a save before it existed: 256). In the
                                // struct's padding, so its size and the settings stored after it do not move.
} mcs_settings_t;

_Static_assert(sizeof(mcs_settings_t) == 124, "the spool's settings block keeps its size (the blocks after it)");

static mcs_settings_t mcs_cfg;
static nvs_address_t mcs_nvs;

// When the spindle last ran (a warm-up is due after it has been off a while), from the parser's modal state.
static bool mcs_spindle_seen;   // it has run since boot (before that: cold)
static uint32_t mcs_spindle_last_on;

// The Flight Recorder's note of a pause (it declares nothing the spool needs: weak, absent without it).
// code: 0 paused, 1 resumed, 2 resumed with the warm-up skipped, 3 a new tool length taken as a shift.
void fr_spool_event (uint8_t code, uint32_t record) __attribute__((weak));

static on_unknown_sys_command_ptr mcs_next_unknown_sys_command;
static on_execute_realtime_ptr mcs_next_execute_realtime;
static on_reset_ptr mcs_next_reset;
static driver_reset_ptr mcs_next_driver_reset;
static bool mcs_refused;                // a $MCS line of a pause's was refused since the foreground last looked
#ifndef MC_REFUSE_SETUP
#define MC_REFUSE_SETUP 0               // 1: refuse G68.2, G43.4 and the like in words, and all G-code after it
                                        // (mc_refuse.c)
#endif
#if MC_REFUSE_SETUP
static bool mcs_refused_setup;          // such a code was refused: no G-code and no job until a reset
static void mc_refuse_init (void);
#endif
static volatile bool mcs_reset_seen;   // a soft reset (stop, E-stop, alarm) since the foreground last looked
static float mcs_run_tlo[N_AXIS];      // the tool length offset the job started with
static on_report_options_ptr mcs_next_report_options;

// ---- helpers ------------------------------------------------------------------------------------

static uint32_t crc32_of (const uint8_t *p, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;

    while(n--) {
        c ^= *p++;
        for(int k = 0; k < 8; k++)
            c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }

    return ~c;
}

static bool record_ok (const mcs_record_t *r)
{
    mcs_record_t t = *r;

    t.crc = 0;
    return crc32_of((const uint8_t *)&t, sizeof(t)) == r->crc;
}

static int b64_value (char ch)
{
    if(ch >= 'A' && ch <= 'Z') return ch - 'A';
    if(ch >= 'a' && ch <= 'z') return ch - 'a' + 26;
    if(ch >= '0' && ch <= '9') return ch - '0' + 52;
    if(ch == '+') return 62;
    if(ch == '/') return 63;
    return -1;
}

static int b64_decode (const char *s, uint8_t *out, int max)
{
    int n = 0, bits = 0;
    uint32_t acc = 0;

    for(; *s && *s != '='; s++) {
        int v = b64_value(*s);
        if(v < 0)
            return -1;
        acc = (acc << 6) | (uint32_t)v;
        bits += 6;
        if(bits >= 8) {
            bits -= 8;
            if(n >= max)
                return -1;
            out[n++] = (uint8_t)(acc >> bits);
        }
    }

    return n;
}

// The limits stamp, from this controller's settings in the units $$ reports.
static uint32_t limits_stamp (void)
{
    static char buf[64 * N_AXIS];
    int n = 0;

    // mc_fstr, not "%.3f": the same digits, without newlib's float printf (see mc_fstr in mc_adapter.c)
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        n += snprintf(buf + n, sizeof(buf) - n, "%s,%s,%s,%s;", mc_fstr(settings.axis[idx].steps_per_mm, 3),
                      mc_fstr(settings.axis[idx].max_rate, 3), mc_fstr(settings.axis[idx].acceleration / 3600.0f, 3),
                      mc_fstr(settings.axis[idx].jerk / 216000.0f, 3));

    return crc32_of((const uint8_t *)buf, (size_t)n);
}

static int32_t nm_to_steps (int64_t nm, uint_fast8_t idx)
{
    return (int32_t)lround((double)nm * 1e-6 * settings.axis[idx].steps_per_mm);
}

// The job ends. If the machine is moving, it is held, and mcs_step throws away what motioncore still has queued once
// the hold completes: an ended job's path must not go on at the next cycle start. Found on the A7 bench: a G43.1
// mid-job ended the job and held the machine, but source_next went on handing out records, and
// after a cycle start the whole rest of the job ran with the old tool length.
static void stop (const char *why)
{
    mcs.error = why;
    mcs.phase = Mcs_Error;
    pz.state = Pause_None;
    pz.queued = false;
    mcs.op.pending = mcs.op.handed = false;
    mcs.sb_hold = false;
    // Motion queued counts too: a job ending as its first records are primed (a record refused as it is read, the
    // travel check's first test on the bench) is not moving yet, and the cycle that starts next rthe
    // records already handed over, the job in ERROR meanwhile. mcs_step holds it once it moves.
    if((state_get() & (STATE_CYCLE | STATE_HOLD)) || core.count || st_timed_pending() ||
       mc_adapter_state() == MC_RUNNING || mc_adapter_state() == MC_PAUSING) {
        mcs.halting = true;
        if(state_get() & (STATE_CYCLE | STATE_HOLD))
            system_set_exec_state_flag(EXEC_FEED_HOLD);
    }
}

// ---- the store ----------------------------------------------------------------------------------------

#if MCS_STORE_SD

// The SD store (mc_spool_sd.c): the card starts in the background; until it is up and its region confirmed, puts
// and gets fail (a W line is refused) and the [MCSD] line says why.
static bool fl_wait_step (void)
{
#if MC_CORE_TASK_EXECUTE
    task_execute(false);
#endif
    return protocol_execute_realtime();
}

static bool store_up (void) { return mc_spool_sd_ready(); }
static bool store_put (const mcs_record_t *r) { return mc_spool_sd_ready() && mcs_sd_put(r); }
static bool store_get (uint32_t i, mcs_record_t *r) { return mc_spool_sd_ready() && mcs_sd_get(i, r); }
static void store_clear (void)
{
    mc_spool_sd_job_check();            // a new job: the card's spool file is still where it was
    if(mc_spool_sd_ready())
        mcs_sd_clear();
}
static void store_service (void)
{
    // A job whose card fails keeps what it has stored: the card is taken back only if it is the same one, its file where
    // it was. Looking for the file blocks (FatFs): only with the machine at rest, paused or not started.
    bool keep = mcs.stored && (mcs.phase == Mcs_Run || mcs.phase == Mcs_Idle);
    bool rest = (mcs.phase != Mcs_Run || pz.state == Pause_Paused) && !pz.queued && state_get() == STATE_IDLE &&
                !plan_get_current_block() && !st_timed_pending() && !st_is_stepping();
    mc_spool_sd_service(mcs.read, keep, rest);
}
static void store_seek (uint32_t i)
{
    if(mc_spool_sd_ready())
        mcs_sd_seek(i);
}
static void store_init (void) { mc_spool_sd_init(); }

#else

static bool store_put (const mcs_record_t *r)
{
    if(mcs.stored >= MCS_CAPACITY)
        return false;
    ram_store[mcs.stored] = *r;
    return true;
}

static bool store_get (uint32_t i, mcs_record_t *r)
{
    if(i >= mcs.stored)
        return false;
    *r = ram_store[i];
    return true;
}

static bool store_up (void) { return true; }
static void store_clear (void) {}
static void store_service (void) {}
static void store_seek (uint32_t i) { (void)i; }
static void store_init (void) {}

#endif

// ---- the tool -----------------------------------------------------------------------------------------

// Whether the stretch computed for tool block t can run with the tool length offset set now: the Z shift it takes
// (live - t->tlo, nm), or why not. The shift must be one the PC's clearance check accepted, and the stretch shifted
// must stay inside the travel (grblHAL's work envelope, known once Z is homed).
static const char *tool_shift (const mcs_tool_t *t, int64_t *shift)
{
    float d = gc_state.modal.tool_length_offset[Z_AXIS] - t->tlo;

    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
        if(idx != Z_AXIS && gc_state.modal.tool_length_offset[idx] != mcs_run_tlo[idx])
            return "a tool length offset outside Z: only Z is shifted";
    }
    if(!(t->flags & MCS_TOOL_INFO))
        return "no tool block for this stretch";
    if(!isfinite(d) || d < t->shift_lo - 0.0005f || d > t->shift_hi + 0.0005f)
        return "the tool length is outside what the job accepts";
    *shift = (int64_t)llround((double)d * 1e6);
    if(sys.homed.mask & bit(Z_AXIS)) {
        double lo = sys.work_envelope.min.values[Z_AXIS], hi = sys.work_envelope.max.values[Z_AXIS];
        if((double)(t->z_min + *shift) * 1e-6 < lo - 0.001 || (double)(t->z_max + *shift) * 1e-6 > hi + 0.001)
            return "with this tool length the job leaves the Z travel";
    }

    return NULL;
}

static void pause_at_tool_change (const char *why);
static const char *tool_change_why (bool by_hand);
static const char *pause_command (const char *arg);
static bool at_point (const int64_t *nm, const int64_t *rot);
static status_code_t macro_status (status_code_t status);
static void macro_status_hold (void);
static void macro_status_release (void);
static status_code_t mc_home_command (const char *arg);    // mc_home.c
static float number (const char *s, const char **end);
static void mc_home_init (void);
static void pause_at_op (bool tool, const char *message);
static void pause_begin (sys_state_t state);
static bool record_get (uint32_t i, mcs_record_t *h, bool *reset);
static const char *axc_header (const mcs_record_t *h, bool *axc);

// ---- non-motion records -------------------------------------------------------------------------

static const mc_source_t source;                            // the piece source (below)
static void pz_message (const char *text);
static bool spindle_on (void);
static uint32_t mcp_probe_tool (void);
static bool mcp_m0_lift (void);
static uint32_t mcp_link_s (void);
static uint32_t mcp_link_lift (void);
bool mc_spool_starved (void);
static status_code_t mcp_command (char *arg);
#if MCS_STORE_SD
static const char *trace_command (const char *a);
static const char *trace_dump (const char *a);
#endif
void mc_spool_late_init (void);
static int64_t steps_to_nm (int32_t steps, uint_fast8_t idx);

// Rotary axes: A, B, C are grblHAL's axes 3, 4, 5, as many as N_AXIS has; their positions
// in millionths of a degree (steps_to_nm's rule, steps per degree: degrees x 1e6, as mm x 1e6 is nanometres).
#define MCS_ROT (N_AXIS > 3 ? (N_AXIS - 3 > MCS_ROTARY_AXES ? MCS_ROTARY_AXES : N_AXIS - 3) : 0)
static void rot_from_machine (int64_t *rot);

// Spindle (8): aux 0 off (M5), 1 clockwise (M3), 2 counter-clockwise (M4); value rpm. Coolant (9): value the
// state, bit 0 flood (M8), bit 1 mist (M7), 0 off (M9). Dwell (10): value seconds (G4 P). Tool change (11):
// value the tool number (M6 T). Each runs at rest at its point on the path, through grblHAL's own parser,
// as the G-code block it stands for: what grblHAL does for that block on the G-code path, it does here
// (the planner sync, spin-up and coolant delays, at-speed checks, its modal state, the tool change in
// whatever form the machine has: manual, tool_change.c's modes or an ATC plugin).

static bool op_valid (const mcs_record_t *r)
{
    if(r->kind == McsKind_Probe) {
        uint32_t rule = MCS_PROBE_RULE(r->aux);
        if(r->aux & ~0xF3F3u || rule > MCS_PROBE_PC || MCS_PROBE_CS(r->aux) > 9 || MCS_PROBE_AXIS(r->aux) > 2)
            return false;
        if(!isfinite(r->probe.feed) || r->probe.feed <= 0.0f || !isfinite(r->probe.latch_feed) ||
           r->probe.latch_feed < 0.0f || !isfinite(r->probe.back) || r->probe.back < 0.0f || !isfinite(r->probe.value))
            return false;
        for(uint_fast8_t idx = 0; idx < 3; idx++)
            if(r->probe.target[idx] > 100000000000LL || r->probe.target[idx] < -100000000000LL)     // 100 m
                return false;
        return true;
    }

    if(r->kind == McsKind_ProgramStop)
        return r->aux <= MCS_STOP_HAND;

    if(r->kind == McsKind_GCode)                // its text in it and its continuations
        return r->aux >= 1 && r->aux <= MCS_MSG_MAX && r->n_cont == (r->aux - 1) / 48;

    if(r->kind == McsKind_Output)               // a digital output, on or off (the port is checked as it runs)
        return !(r->aux & ~(0xFFu | MCS_OUTPUT_SYNC)) && (r->op.value == 0.0f || r->op.value == 1.0f);

    float v = r->op.value;

    if(!isfinite(v) || v < 0.0f)
        return false;
    switch(r->kind) {
        case McsKind_Spindle: return r->aux <= 2u;
        case McsKind_Coolant: return v == truncf(v) && v <= 3.0f;
        case McsKind_Dwell: return true;
        case McsKind_ToolChange: return v == truncf(v) && v < 1e6f;
    }
    return false;
}

// A spindle or coolant record that changes nothing is passed over without a stop, as grblHAL's parser passes
// over such a block without a sync. Every op before it has run (feeding waits at each), so the state now is
// the state at its point.
static bool op_changes_nothing (const mcs_record_t *r)
{
    if(r->kind == McsKind_Spindle) {
        spindle_t *sp = gc_spindle_get(-1);
        bool on = r->aux != 0, ccw = r->aux == 2;
        return sp && sp->state.on == on && (!on || (sp->state.ccw == ccw && sp->rpm == r->op.value));
    }
    if(r->kind == McsKind_Coolant)
        return (gc_state.modal.coolant.value & 3u) == (uint8_t)r->op.value;

    return false;
}

// The tick log's record of an op: O <tick> <begin|end> <seq> <kind> <aux> <value> <ms>
// <x y z steps> <spindle on> <ccw> <rpm> <coolant bits>, the ms being grblHAL's clock (sim time in the sim).
static void op_log (const char *phase)
{
    spindle_t *sp = gc_spindle_get(-1);

    TLOG("O %lu %s %lu %u %lu %a %lu %ld %ld %ld %d %d %a %u\n", (unsigned long)st.ticks, phase,
         (unsigned long)mcs.op.seq, (unsigned)mcs.op.kind, (unsigned long)mcs.op.aux, (double)mcs.op.value,
         (unsigned long)(hal.get_elapsed_ticks ? hal.get_elapsed_ticks() : 0), (long)sys.position[0],
         (long)sys.position[1], (long)sys.position[2], sp ? (int)sp->state.on : 0, sp ? (int)sp->state.ccw : 0,
         sp ? (double)sp->rpm : 0.0, (unsigned)(gc_state.modal.coolant.value & 3u));
}

// Run a G-code block through grblHAL's parser (upper case, no spaces: as the protocol hands it over).
static bool op_block (const char *text)
{
    char line[96];
    status_code_t s;

    strncpy(line, text, sizeof(line) - 1);
    line[sizeof(line) - 1] = '\0';
    if(mcs_reset_seen || mcs.phase != Mcs_Run)
        return false;                       // a reset or a stop came during the block before: the job is over
    // grblHAL feed-holds after every block it runs while single block is on: the spool's own blocks (a record's
    // spindle, coolant, dwell, probe) are one line of the job, and the spool stops after it itself.
    bool sb = sys.flags.single_block;
    sys.flags.single_block = Off;
    s = gc_execute_block(line);
    sys.flags.single_block = sb;
    if(mcs_reset_seen || mcs.phase != Mcs_Run)
        return false;
    if(s != Status_OK) {
        snprintf(mcs.why, sizeof(mcs.why), "record %lu: %.40s refused, error:%d", (unsigned long)mcs.op.seq, text, (int)s);
        stop(mcs.why);
        return false;
    }

    return true;
}

// A probe record at rest: grblHAL runs the touch cycle (its G38 blocks run the whole move inside the
// parser, the realtime hook running meanwhile with mcs_in_op set), then the record's rule sets what it measured. The
// machine is handed over as for a tool change (op.handed: the checks of a changed tool length and the stale pause wait
// for it) and taken back in op_poll. A work offset or tool length it sets reaches the rest of the job through the
// existing paths: the active work offset changed makes the rest stale (the job pauses, BearCAM sends the rest by CONT);
// a tool length is the stretch's shift with tool blocks, else stale too.
// A probe stretch: the tool block running now is the probe's (MCS_TOOL_PROBE).
static bool probe_stretch (void)
{
    return mcs.tool_info && (mcs.tool.flags & MCS_TOOL_PROBE);
}

// The probe's tool number for G-code typed at the console: $797 (mc_profile.c), 99 by default, 0 for none.

// The spindle stays off while the probe is in: a probe stretch of a running job, or the probe's tool number loaded.
// The spindle is switched off at once and grblHAL's modal state follows (an M5 queued); told once.
static void probe_spindle_lock (void)
{
    static bool told;
    bool probe_in = (mcs.phase == Mcs_Run && probe_stretch()) ||
                    (mcp_probe_tool() && gc_state.tool && gc_state.tool->tool_id == mcp_probe_tool());

    if(!probe_in || !spindle_on()) {
        told = false;
        return;
    }
    spindle_all_off(false);
    if(!told) {
        told = true;
        grbl.enqueue_gcode("M5");
        pz_message("the probe is in: the spindle stays off");
    }
}

// The last 16 probe results and unexpected contacts, for BearCAM after a lost link ($MCS=PROBES: a link lost at a
// group's PC pause would otherwise methe whole group again). In RAM: a power cut loses them (the
// job is lost then anyway). Each carries n (counted since boot), job (RUNs since boot) and part (the CONT spools of the
// job): a CONT spool numbers its records from 1 again, so record alone does not say which touch it was.
#define MCS_PROBE_LOG 16
typedef struct {
    uint32_t n, record;
    uint16_t job, part;
    char kind;                  // 'P' a probe record's result, 'C' an unexpected contact (a protected move)
    uint8_t contact, rule;
    int32_t at[3], stop[3];     // steps: the latched point; a contact's stop point
    double found;               // the rule's value (dev, offset, tlo, work)
} plog_t;
static plog_t plog[MCS_PROBE_LOG];
static uint32_t plog_n;
static uint16_t plog_job, plog_part;

static const plog_t *plog_add (char kind, uint32_t record, bool contact, uint8_t rule, const int32_t *at,
                               const int32_t *stop, double found)
{
    plog_t *e = &plog[plog_n % MCS_PROBE_LOG];
    e->n = ++plog_n;
    e->record = record;
    e->job = plog_job;
    e->part = plog_part;
    e->kind = kind;
    e->contact = contact;
    e->rule = rule;
    memcpy(e->at, at, sizeof(e->at));
    if(stop)
        memcpy(e->stop, stop, sizeof(e->stop));
    e->found = found;
    return e;
}

static const char *const probe_rule_name[4] = { "check", "wcs", "tool", "pc" };

// The entry as the line pushed when it happened, with n, job and part at the end.
static void plog_line (const plog_t *e, char *line, size_t size)
{
    char at[6][16];
    for(uint_fast8_t idx = 0; idx < 3; idx++) {
        strcpy(at[idx], mc_fstr((double)e->at[idx] / settings.axis[idx].steps_per_mm, 4));
        strcpy(at[idx + 3], mc_fstr((double)e->stop[idx] / settings.axis[idx].steps_per_mm, 4));
    }
    if(e->kind == 'C')
        snprintf(line, size, "[MCS:CONTACT|record=%lu|mpos=%s,%s,%s|stop=%s,%s,%s|n=%lu|job=%u|part=%u]" ASCII_EOL,
                 (unsigned long)e->record, at[0], at[1], at[2], at[3], at[4], at[5], (unsigned long)e->n,
                 (unsigned)e->job, (unsigned)e->part);
    else
        snprintf(line, size, "[MCS:PROBE|record=%lu|contact=%d|mpos=%s,%s,%s|rule=%s|%s=%s|n=%lu|job=%u|part=%u]"
                 ASCII_EOL, (unsigned long)e->record, (int)e->contact, at[0], at[1], at[2], probe_rule_name[e->rule],
                 e->rule == MCS_PROBE_CHECK ? "dev" : e->rule == MCS_PROBE_WCS ? "offset" :
                 e->rule == MCS_PROBE_TOOL ? "tlo" : "work", e->contact ? mc_fstr(e->found, 4) : "none",
                 (unsigned long)e->n, (unsigned)e->job, (unsigned)e->part);
}

// $MCS=PROBES: the log, oldest first, after a line with how many and the last n.
static void plog_report (void)
{
    static char line[200];
    uint32_t k = plog_n < MCS_PROBE_LOG ? plog_n : MCS_PROBE_LOG;
    snprintf(line, sizeof(line), "[MCS:PROBES|count=%lu|last=%lu|job=%u|part=%u]" ASCII_EOL, (unsigned long)k,
             (unsigned long)plog_n, (unsigned)plog_job, (unsigned)plog_part);
    hal.stream.write(line);
    for(uint32_t i = plog_n - k; i < plog_n; i++) {
        plog_line(&plog[i % MCS_PROBE_LOG], line, sizeof(line));
        hal.stream.write(line);
    }
}

// Protected moves: in a probe stretch every motion record watches the probe, not only
// the probe records. The stepper interrupt latches a contact as G38's latch does (the core patch's st_backend.watch:
// sys.probe_position at the step it read the probe), the adapter stops motioncore at once (the probe lead; the
// stretch's pieces are acceleration-limited, as probe moves are), and the job pauses where it stopped, in place: no
// alarm, no reset, the position kept. grblHAL's own probe protection ($65 bit 5) is a pin interrupt that would raise an
// alarm on the same contact: while the watch is on the probe is in grblHAL's probing mode, as in a G38 cycle, which
// turns that off. The watch is armed at once, except for the first motion after a probe record (its touch leaves the
// probe touching, and the writer's next move is the retract): that one is armed once the probe reads clear.
static bool watch_on, watch_after_probe, watch_contact_seen, contact_report;
static int32_t contact_at[3];       // steps: the latched point
static uint32_t watch_first_seq;    // armed once clear: the record it is for (the retract); the next one arms

static void probe_watch_off (void)
{
    if(watch_on) {
        st_backend.watch = 0;
        if(settings.probe.enable_protection)
            hal.probe.configure(false, false);
        watch_on = false;
    }
}

// At rest after a contact: the record the machine stopped in (the contact is in it, or within the overtravel in the one
// before), the latched point and where it stopped, machine coordinates.
static void contact_reported (void)
{
    static char line[200];
    int32_t stop[3] = { sys.position[0], sys.position[1], sys.position[2] };

    contact_report = false;
    plog_line(plog_add('C', pz.seq ? pz.seq : mcs.read, true, 0, contact_at, stop, 0.0), line, sizeof(line));
    hal.stream.write(line);
}

static void probe_watch_on (void)
{
    if(!watch_on) {
        if(settings.probe.enable_protection)
            hal.probe.configure(false, true);
        st_backend.contact = watch_contact_seen = false;
        st_backend.watch = watch_after_probe ? 1 : 2;
        watch_after_probe = false;
        watch_first_seq = 0;
        watch_on = true;
    }
}

// A piece of a probe stretch's motion record (a line, an arc, a spline's piece), as it is handed over: protected.
// Messages ((MSG,...), McsKind_Message): read with their continuations, they wait for the next motion piece handed over
// (state 1), go with it (state 2, its tag), and are shown when the motion reaches it (mc_adapter_reached), or at the
// end if no move follows. The reader runs a look-ahead ahead of the motion, so they are kept in order in a ring
// (8 entries, 512 bytes of text); when it is full the reader waits for the oldest to be shown.
#define MSG_Q 8
#define MSG_BYTES 512u
static char msg_text[MSG_BYTES];
static uint32_t msg_wr, msg_rd;                 // bytes written, freed
static struct { uint8_t state; uint16_t len; uint32_t tag, at; } msg_q[MSG_Q];
static uint32_t msg_head, msg_tail;             // entries added, shown

static void msg_show_front (void)
{
    char out[MCS_MSG_MAX + 1];
    typeof(msg_q[0]) *e = &msg_q[msg_tail % MSG_Q];
    for(uint32_t k = 0; k < e->len; k++)
        out[k] = msg_text[(e->at + k) % MSG_BYTES];
    out[e->len] = '\0';
    msg_rd = e->at + e->len;                // first: a write that waits for USB can come here again from inside its wait
    msg_tail++;
    hal.stream.write_all("[MSG:");
    hal.stream.write_all(out);
    hal.stream.write_all("]" ASCII_EOL);
}

// The messages whose pieces the motion has reached, in order; with all true, every one still waiting (the end).
static void msg_poll (bool all)
{
    uint32_t tag;
    while(mc_adapter_reached(&tag))
        while(msg_tail != msg_head && msg_q[msg_tail % MSG_Q].state == 2 && msg_q[msg_tail % MSG_Q].tag == tag)
            msg_show_front();
    if(all)
        while(msg_tail != msg_head)
            msg_show_front();
}

// A pause sets the reader back to record tag (0: it stays where it is): the messages already reached are shown; those read
// after that record are dropped, as they are read again; one read before it, its piece not reached, waits for the
// next piece.
static void msg_rewind (uint32_t tag)
{
    msg_poll(false);
    uint32_t i = msg_tail;
    for(; i != msg_head; i++) {
        typeof(msg_q[0]) *e = &msg_q[i % MSG_Q];
        if(tag && (e->state == 1 || e->tag > tag))
            break;
        e->state = 1;
    }
    if(i != msg_head) {
        msg_wr = msg_q[i % MSG_Q].at;
        msg_head = i;
    }
}

// A CONT, a RUN: the messages already reached are shown, the rest dropped.
static void msg_drop (void)
{
    msg_poll(false);
    msg_tail = msg_head;
    msg_rd = msg_wr;
}

// A G-code record (McsKind_GCode): its text, read with its continuations as the op is taken, run at rest by op_run. Only
// G10 L1/L2/L10/L20 (work offsets and tool table entries mid-program, as a streamed program would set them: the writer
// has already moved the positions): words G L P X Y Z A B C R, G 10, L one of the four, P given.
static char gcode_op_text[MCS_MSG_MAX + 1];
static bool gcode_running;        // a G-code record runs: the offsets it changes are the spool's own (no stale pause)

static bool gcode_allowed (const char *t)
{
    bool g = false, l = false, p = false;
    while(*t) {
        char c = *t++;
        if(c == ' ')
            continue;
        if(c >= 'a' && c <= 'z')
            c -= 'a' - 'A';
        if(!strchr("GLPXYZABCR", c))
            return false;
        if(*t == '-' || *t == '+')
            t++;
        const char *e;
        float v = number(t, &e);
        if(e == t)
            return false;
        t = e;
        if(c == 'G') {
            if(g || v != 10.0f)
                return false;
            g = true;
        } else if(c == 'L') {
            if(l || !(v == 1.0f || v == 2.0f || v == 10.0f || v == 20.0f))
                return false;
            l = true;
        } else if(c == 'P')
            p = true;
    }
    return g && l && p;
}

// 1: its text is taken; 0: a continuation can't be read yet; -1: refused (mcs.why).
static int gcode_text (const mcs_record_t *r)
{
    mcs_record_t t;
    uint32_t len = r->aux;
    memcpy(gcode_op_text, r->raw, len < 48 ? len : 48);
    for(uint32_t k = 1; k <= r->n_cont; k++) {
        if(!store_get(mcs.read + k, &t))
            return 0;
        if(t.seq != r->seq + k || t.kind != McsKind_Cont || t.aux != MCS_CONT_TEXT || !record_ok(&t)) {
            snprintf(mcs.why, sizeof(mcs.why), "record %lu: a G-code record without its text", (unsigned long)r->seq);
            return -1;
        }
        uint32_t n = len - 48 * k;
        memcpy(gcode_op_text + 48 * k, t.raw, n < 48 ? n : 48);
    }
    gcode_op_text[len] = '\0';
    if(!gcode_allowed(gcode_op_text)) {
        snprintf(mcs.why, sizeof(mcs.why), "record %lu: G-code not allowed on a spool: %.32s", (unsigned long)r->seq,
                 gcode_op_text);
        return -1;
    }
    return 1;
}

// Synchronised outputs waiting (M62/M63) go with the next motion piece handed over: the adapter switches them as its
// motion starts. Messages waiting go with it too.
static void attach_outputs (mc_piece_t *p)
{
    for(uint32_t i = msg_tail; i != msg_head; i++)
        if(msg_q[i % MSG_Q].state == 1) {
            msg_q[i % MSG_Q].state = 2;
            msg_q[i % MSG_Q].tag = p->tag;
            p->notify = true;
        }
    p->out_n = mcs.out_n;
    for(uint_fast8_t j = 0; j < mcs.out_n; j++) {
        p->out_port[j] = mcs.out_port[j];
        p->out_on[j] = mcs.out_on[j];
    }
    mcs.out_n = 0;
}

// Outputs or messages wait for the next piece and the adapter's list of such pieces is full: the piece waits too, until the
// motion has reached one of them (before: the ninth was handed over and its outputs never switched).
static bool attach_wait (void)
{
    bool any = mcs.out_n != 0;

    for(uint32_t i = msg_tail; !any && i != msg_head; i++)
        any = msg_q[i % MSG_Q].state == 1;
    return any && mc_adapter_out_room() == 0;
}

static void protect_piece (mc_piece_t *p, uint32_t seq)
{
    if(!probe_stretch())
        return;
    if(p->seg.a_max > 0.0f)
        p->seg.j_max = p->seg.a_max * 1000.0f;
    if(!mcs_in_op)
        probe_watch_on();   // before the piece is queued: the adapter's lead is the probe lead from its start
    // Armed once clear is for the first record only (the retract): if the probe still touches when the next one runs,
    // that is a contact ; probe_watch arms it once this one has retired.
    if(watch_on && st_backend.watch == 1 && !watch_first_seq)
        watch_first_seq = seq;
}

static void probe_watch (sys_state_t state)
{
    bool contact = st_backend.contact;

    if(contact && !watch_contact_seen && mcs.phase == Mcs_Run && pz.state == Pause_None && !mcs.halting) {
        static char text[160];
        char at[3][16];
        for(uint_fast8_t idx = 0; idx < 3; idx++) {
            contact_at[idx] = sys.probe_position[idx];
            strcpy(at[idx], mc_fstr((double)contact_at[idx] / settings.axis[idx].steps_per_mm, 4));
        }
        probe_watch_off();
        mcs.n_contact++;
        pause_begin(state);
        pz.skip_lift = true;                        // in place: the operator jogs the probe clear
        mcs.stop_by = Stop_Contact;
        contact_report = true;                      // [MCS:CONTACT] at rest (contact_reported)
        snprintf(text, sizeof(text), "spool pausing: unexpected probe contact at machine %s, %s, %s: jog clear; BearCAM "
                 "sends the rest ($MCS=CONT), or $MCS=RESUME", at[0], at[1], at[2]);
        pz_message(text);
    }
    watch_contact_seen = contact;

    bool want = mcs.phase == Mcs_Run && probe_stretch() && pz.state == Pause_None && !mcs.halting && !mcs_in_op &&
                !mcs.op.handed;
    if(want)
        probe_watch_on();
    else
        probe_watch_off();
    if(watch_on && watch_first_seq && mcs.retired >= watch_first_seq) {
        if(st_backend.watch == 1)
            st_backend.watch = 2;           // the retract is done and the probe still touches: the next record arms
        watch_first_seq = 0;
    }
}

static double probe_off (uint_fast8_t idx)
{
    return (double)gc_state.modal.g5x_offset.data.coord.values[idx] + (double)gc_state.g92_offset.coord.values[idx] +
           (double)gc_state.modal.tool_length_offset[idx];
}

static bool probe_touch (const char *g38, const double *target_mpos, float feed)
{
    char text[96];

    // G21 G90 for the block (the spool's numbers are mm, absolute), put back after by probe_run
    snprintf(text, sizeof(text), "G21G90%sX%sY%sZ%sF%s", g38, mc_fstr(target_mpos[0] - probe_off(0), 4),
             mc_fstr(target_mpos[1] - probe_off(1), 4), mc_fstr(target_mpos[2] - probe_off(2), 4), mc_fstr(feed, 3));
    if(!op_block(text))
        return false;
    if(state_get() == STATE_ALARM) {
        snprintf(mcs.why, sizeof(mcs.why), "record %lu: probe alarm (no contact, or touching at the start)",
                 (unsigned long)mcs.op.seq);
        stop(mcs.why);
        return false;
    }

    return true;
}

static void probe_run (void)
{
    static const char *const g38[4] = { "G38.2", "G38.3", "G38.4", "G38.5" };
    static char line[200];
    const mcs_record_t *r = &mcs.op.rec;
    const char *g = g38[r->aux & MCS_PROBE_G38_MASK];
    uint32_t rule = MCS_PROBE_RULE(r->aux), axis = MCS_PROBE_AXIS(r->aux), cs = MCS_PROBE_CS(r->aux);
    bool incremental = gc_state.modal.distance_incremental, imperial = gc_state.modal.units_imperial, ok;
    double start[3], target[3], hit[3], text_v;
    char text[64];

    if(!probe_stretch()) {
        snprintf(mcs.why, sizeof(mcs.why), "record %lu: a probe record outside a probe stretch (no probe tool block)",
                 (unsigned long)mcs.op.seq);
        stop(mcs.why);
        return;
    }
    if(!mc_adapter_set_source(NULL))
        return;                                             // not at rest after all: the next call
    mcs.src_held = false;
    sync_position();
    mcs.op.handed = true;
    for(uint_fast8_t idx = 0; idx < 3; idx++) {
        start[idx] = (double)sys.position[idx] / settings.axis[idx].steps_per_mm;
        target[idx] = (double)r->probe.target[idx] * 1e-6;
    }

    ok = probe_touch(g, target, r->probe.feed);
    if(ok && sys.flags.probe_succeeded && r->probe.latch_feed > 0.0f && r->probe.back > 0.0f) {
        // back off along the move from the contact, then the slow touch
        double d[3], len = 0.0;
        for(uint_fast8_t idx = 0; idx < 3; idx++) {
            d[idx] = target[idx] - start[idx];
            len += d[idx] * d[idx];
        }
        len = sqrt(len);
        for(uint_fast8_t idx = 0; idx < 3; idx++)
            hit[idx] = (double)sys.probe_position[idx] / settings.axis[idx].steps_per_mm -
                       (len > 0.0 ? d[idx] / len : 0.0) * (double)r->probe.back;
        snprintf(text, sizeof(text), "G21G53G0X%sY%sZ%s", mc_fstr(hit[0], 4), mc_fstr(hit[1], 4), mc_fstr(hit[2], 4));
        ok = op_block(text) && protocol_buffer_synchronize() && mcs.phase == Mcs_Run &&
             probe_touch(g, target, r->probe.latch_feed);
    }
    if(ok && incremental)
        ok = op_block("G91");
    if(ok && imperial)
        ok = op_block("G20");
    if(!ok || mcs.phase != Mcs_Run)
        return;                                             // ended (op_block or the alarm said why)

    bool contact = sys.flags.probe_succeeded;
    for(uint_fast8_t idx = 0; idx < 3; idx++)
        hit[idx] = (double)sys.probe_position[idx] / settings.axis[idx].steps_per_mm;
    mcs.n_probe++;
    // what the rule found or sets: CHECK the deviation from value (work coordinates of the active system), WCS the
    // work offset written, TOOL the tool length (all along `axis`; TOOL in Z)
    double found = 0.0;
    if(rule == MCS_PROBE_PC)
        found = hit[axis] - probe_off(axis);                // the trigger point's work coordinate along axis
    else if(rule == MCS_PROBE_CHECK)
        found = hit[axis] - probe_off(axis) - (double)r->probe.value;
    else if(rule == MCS_PROBE_WCS)
        found = hit[axis] - (double)r->probe.value - (double)gc_state.g92_offset.coord.values[axis] -
                (double)gc_state.modal.tool_length_offset[axis];
    else
        found = hit[Z_AXIS] - (double)r->probe.value;
    {
        int32_t at[3] = { sys.probe_position[0], sys.probe_position[1], sys.probe_position[2] };
        plog_line(plog_add('P', mcs.op.seq, contact, (uint8_t)rule, at, at, found), line, sizeof(line));
    }
    hal.stream.write_all(line);

    if(rule == MCS_PROBE_CHECK) {
        if(contact && r->probe.tol > 0.0f && fabs(found) > (double)r->probe.tol) {
            static char text[112];
            snprintf(text, sizeof(text), "spool paused at the probe, record %lu: %s mm from where it should be "
                     "(tolerance %s)", (unsigned long)mcs.op.seq, mc_fstr(found, 4), mc_fstr(r->probe.tol, 4));
            pause_at_op(false, text);
        }
        return;
    }
    if(!contact) {
        snprintf(mcs.why, sizeof(mcs.why), "record %lu: no probe contact, nothing measured", (unsigned long)mcs.op.seq);
        stop(mcs.why);
        return;
    }
    if(rule == MCS_PROBE_PC) {
        static char text[100];
        snprintf(text, sizeof(text), "spool paused at the probe, record %lu, for BearCAM: CONT with the rest, or RESUME",
                 (unsigned long)mcs.op.seq);
        pause_at_op(false, text);
        return;
    }
    if(rule == MCS_PROBE_WCS) {
        // G10 L2 from the trigger point itself (G10 L20 would take where the machine stopped, past it)
        uint32_t p = cs ? cs : (uint32_t)gc_state.modal.g5x_offset.id + 1;
        static const char *const name[3] = { "X", "Y", "Z" };
        text_v = hit[axis] - (double)r->probe.value - (double)gc_state.g92_offset.coord.values[axis] -
                 (double)gc_state.modal.tool_length_offset[axis];
        snprintf(text, sizeof(text), "G21G10L2P%lu%s%s", (unsigned long)p, name[axis], mc_fstr(text_v, 4));
        ok = op_block(text);
        if(ok && imperial)
            ok = op_block("G20");
        return;                                             // the active system changed: the stale pause follows
    }
    // MCS_PROBE_TOOL
    memcpy(mcs.op.tlo, gc_state.modal.tool_length_offset, sizeof(mcs.op.tlo));     // the length before it
    text_v = found;
    snprintf(text, sizeof(text), "G21G43.1Z%s", mc_fstr(text_v, 4));
    if(!op_block(text) || (imperial && !op_block("G20")))
        return;
    if(mcs.tool_info) {
        int64_t shift;
        const char *why = tool_shift(&mcs.tool, &shift);
        if(why) {
            // as a refused tool change: paused, the operator sets a length the job accepts, $MCS=RESUME takes it
            static char text2[120];
            snprintf(text2, sizeof(text2), "spool paused at the probe, record %lu: %s", (unsigned long)mcs.op.seq, why);
            pause_at_op(true, text2);
            return;
        }
        mcs.shift_nm = shift;
        memcpy(mcs_run_tlo, gc_state.modal.tool_length_offset, sizeof(mcs_run_tlo));
    } else {
        mcs.stale = true;                                   // the rest was computed for the old length: respooled
        pz_message("spool: the probe set a new tool length; the rest of the spool is stale, BearCAM sends the rest "
                   "($MCS=CONT)");
    }
}

// The op at rest: the motion before it has run.
// Between two of the sender's lines. An M6 typed by a sender is a line itself, so none is half read when its macro
// starts; the
// spool's M6 starts one at any moment, and the macro's first line would be put behind the half of a sender's line
// already read
// (refused, and the macro with it), or a whole line's answer would go to the macro (found on the sim: atc_told).
// From the first call the input passes through edge_read, until a line has ended and is answered: then nothing more is
// read, and the next call says true. Half a line with nothing after it for EDGE_QUIET ms is thrown away as a sender's
// CAN does it
// (its rest won't come); a sender that is silent between lines costs that wait too.
#define EDGE_QUIET 250u

static struct {
    stream_read_ptr next;       // the input's own read (NULL: not between)
    bool eol;                   // the last character read ended a line
    bool clean;                 // that line is done: nothing is half read
    bool wanted;                // asked for since the foreground last looked
    uint32_t ms;                // when the last character came
} edge;

static int32_t edge_read (void)
{
    int32_t c;

    if(edge.eol || edge.clean) {                // grblHAL reads again: the line that ended is done
        edge.eol = false;
        edge.clean = true;
        return SERIAL_NO_DATA;
    }
    if((c = edge.next()) == SERIAL_NO_DATA) {
        if(hal.get_elapsed_ticks() - edge.ms < EDGE_QUIET)
            return c;
        c = ASCII_CAN;
    }
    edge.ms = hal.get_elapsed_ticks();
    edge.eol = c == ASCII_LF || c == ASCII_CAN; // not CR: a LF may follow, which grblHAL takes for the same line's end

    return c;
}

static void edge_release (void)
{
    if(edge.next && hal.stream.read == edge_read)
        hal.stream.read = edge.next;            // else the sender changed, and its input with it
    memset(&edge, 0, sizeof(edge));
}

static bool edge_wait (void)
{
    if(edge.next && hal.stream.read != edge_read)
        memset(&edge, 0, sizeof(edge));
    if(edge.clean) {
        edge_release();
        return true;
    }
    if(!edge.next) {
        edge.next = hal.stream.read;
        edge.ms = hal.get_elapsed_ticks();
        hal.stream.read = edge_read;
    }
    edge.wanted = true;

    return false;
}

static void op_run (void)
{
    char text[40];

    probe_watch_off();                      // an op is grblHAL's motion (a G38 cycle, a tool change): not watched
    mcs_in_op = true;
    op_log("begin");
    switch(mcs.op.kind) {

        case McsKind_Spindle:
            if(mcs.op.aux != 0 && probe_stretch()) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu: the spindle on in a probe stretch", (unsigned long)mcs.op.seq);
                stop(mcs.why);
                break;
            }
            if(mcs.op.aux == 0)
                strcpy(text, "M5");
            else
                snprintf(text, sizeof(text), "M%dS%s", mcs.op.aux == 2 ? 4 : 3, mc_fstr(mcs.op.value, 3));  // not %f: mc_fstr
            if(op_block(text))
                mcs.n_spindle++;
            break;

        case McsKind_Coolant:;
            uint8_t want = (uint8_t)mcs.op.value, now = gc_state.modal.coolant.value & 3u;
            bool ok = true;
            if(now & ~want) {                               // M7 and M8 add; only M9 takes away, and takes both
                ok = op_block("M9");
                now = 0;
            }
            if(ok && (want & 1u) && !(now & want & 1u))
                ok = op_block("M8");
            if(ok && (want & 2u) && !(now & want & 2u))
                ok = op_block("M7");
            if(ok)
                mcs.n_coolant++;
            break;

        case McsKind_GCode: {
            // G10 through grblHAL's own parser, in mm and absolute (the writer's), the parser's modes put back after; the
            // offsets and lengths it sets become the job's own (the spool's positions already allow for them: no stale
            // pause), and the change is told as any is ([MCS:CHANGED])
            static char line[MCS_MSG_MAX + 8];
            bool inch = gc_state.modal.units_imperial, rel = gc_state.modal.distance_incremental;
            snprintf(line, sizeof(line), "G21G90%s", gcode_op_text);
            bool sb = sys.flags.single_block;
            sys.flags.single_block = Off;
            sync_position();                    // at rest: the parser at the machine (G10 L10/L20 take its position)
            gcode_running = true;              // grblHAL's NVS write runs the realtime hook (the offset guard) inside it
            status_code_t st = gc_execute_block(line);
            if(inch)
                gc_execute_block(strcpy(line, "G20"));
            if(rel)
                gc_execute_block(strcpy(line, "G91"));
            sys.flags.single_block = sb;
            if(st != Status_OK) {
                gcode_running = false;
                snprintf(mcs.why, sizeof(mcs.why), "record %lu: %.32s refused, error:%d", (unsigned long)mcs.op.seq,
                         gcode_op_text, (int)st);
                stop(mcs.why);
                break;
            }
            offsets_take(&mcs_run_off);
            memcpy(mcs_run_tlo, gc_state.modal.tool_length_offset, sizeof(mcs_run_tlo));
            gcode_running = false;
        }   break;

        case McsKind_Output: {
            // M64/M65 through grblHAL's own parser (its ioports): at rest at the record's point, as coolant is
            uint32_t port = MCS_OUTPUT_PORT(mcs.op.aux);
            if(port >= hal.port.num_digital_out) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu: output %lu does not exist", (unsigned long)mcs.op.seq,
                         (unsigned long)port);
                stop(mcs.why);
                break;
            }
            snprintf(text, sizeof(text), "M%dP%lu", mcs.op.value != 0.0f ? 64 : 65, (unsigned long)port);
            if(op_block(text))
                mcs.n_output++;
        }   break;

        case McsKind_Dwell:
            snprintf(text, sizeof(text), "G4P%s", mc_fstr(mcs.op.value, 4));
            if(op_block(text))
                mcs.n_dwell++;
            break;

        case McsKind_ToolChange:
            // Handed over: grblHAL's planner feeds motioncore again (a tool change may move the machine:
            // tool_change.c's modes, an ATC), and the parser and planner learn where the machine is.
            if(!mc_adapter_set_source(NULL)) {
                mcs_in_op = false;
                return;                                     // not at rest after all: the next call
            }
            mcs.src_held = false;
            sync_position();
            memcpy(mcs.op.tlo, gc_state.modal.tool_length_offset, sizeof(mcs.op.tlo));
            mcs.op.handed = true;
            mcs.op.macro = mcs.op.macro_end = false;
            mcs.op.failed = 0;
            mcs.op.acted = false;
            mcs.op.was = gc_state.tool ? (uint32_t)gc_state.tool->tool_id : 0;
            // grblHAL runs no G-code after a line it refused until one is taken: left from a line the sender had refused
            // during the job, it would refuse a tool change macro's lines
            gc_state.last_error = Status_OK;
            snprintf(text, sizeof(text), "M6T%lu", (unsigned long)mcs.op.value);
            if(op_block(text))
                mcs.n_tool++;
            macro_status_hold();
            mcs_in_op = false;
            return;                                         // finished when grblHAL is idle again (op_poll)

        case McsKind_Probe:
            probe_run();
            watch_after_probe = true;               // the next motion starts touching: armed once clear
            mcs_in_op = false;
            return;                                         // the spool takes the machine back in op_poll

        case McsKind_ProgramStop: {
            // M0, or M1 while grblHAL's optional stop is on (its switch, or 0x88: as the record runs). Our pause:
            // lift, spindle and coolant off, inspect; $MCS=RESUME with the warm-up and approach.
            //
            bool m1 = mcs.op.aux == MCS_STOP_M1;
            // grblHAL's own test for M1, which its newer cores (the sim's, build 20261107) turned round: there the
            // switch enables the stop (optional_stop_enable), in the A7's (20260225) it disables it.
#if GRBL_BUILD >= 20261107
            bool stop = !m1 || (hal.signals_cap.stop_enable ? hal.control.get_state().stop_enable
                                                           : sys.flags.optional_stop_enable);
#else
            bool stop = !m1 || (hal.signals_cap.stop_disable ? !hal.control.get_state().stop_disable
                                                            : !sys.flags.optional_stop_disable);
#endif
            op_log("end");
            mcs.op.pending = false;
            mcs.prev_exit = 1e30f;
            mcs_in_op = false;
            if(stop) {
                static char text[80];
                msg_poll(true);                     // the program's messages for this stop, before it
                pause_begin(STATE_IDLE);
                // As on Haas, Heidenhain, Okuma and Hurco controls: the spindle and
                // coolant stop, the tool stays where the program put it; the lift is an option ($798, off).
                pz.skip_lift = !mcp_m0_lift();
                mcs.stop_by = m1 ? Stop_M1 : Stop_M0;
                if(mcs.op.aux == MCS_STOP_HAND) {
                    // G88: the operator retracts by hand; RESUME goes on from where the machine is then (Z first up to
                    // the next move's height if it is lower), not back to this point
                    pz.skip_lift = pz.hand = true;
                    pz.hand_seq = mcs.op.seq;
                    mcs.stop_by = Stop_Hand;
                    snprintf(text, sizeof(text), "spool stopped for a hand retract (G88), record %lu: retract, then "
                             "$MCS=RESUME", (unsigned long)mcs.op.seq);
                } else
                    snprintf(text, sizeof(text), "spool paused at %s, record %lu: $MCS=RESUME to go on", m1 ? "M1" : "M0",
                             (unsigned long)mcs.op.seq);
                pz_message(text);
            } else if(sys.flags.single_block && !(mcs.op.rec.flags & MCS_FLAG_GOES_ON))
                mcs.sb_hold = true;
            return;
        }
    }
    op_log("end");
    mcs.op.pending = false;
    mcs.prev_exit = 1e30f;                                  // the next piece starts from rest
    mcs_in_op = false;
    if(sys.flags.single_block && !(mcs.op.rec.flags & MCS_FLAG_GOES_ON))
        mcs.sb_hold = true;                                 // single block: a non-motion line is a line too
}

// grblHAL answers a macro's end as the line that started it: an ok, or an error. The line was the spool's, not the
// sender's, and
// a sender that counts replies would be one ahead from then on (found on the sim): that one answer is held back. The
// answers to the macro's own lines go to grblHAL's trap for them, as without this.
static status_message_ptr macro_status_next;

// A tool change's macro still runs, or what it changed in the table is not written to the card yet
// (flexihal_atc/tooltable.c writes it once its file is closed).
#if TOOLTABLE_ENABLE == 2
extern bool tooltable_busy (void);
#define MACRO_BUSY() (hal.stream.file || tooltable_busy())
#else
#define MACRO_BUSY() (hal.stream.file != NULL)
#endif

static void macro_status_release (void)
{
    if(macro_status_next) {
        if(grbl.report.status_message == macro_status)
            grbl.report.status_message = macro_status_next;
        macro_status_next = NULL;
    }
}

static status_code_t macro_status (status_code_t status)
{
    if(hal.stream.file)
        return macro_status_next(status);
    macro_status_release();

    return status;
}

static void macro_status_hold (void)
{
    if(hal.stream.file && !macro_status_next) {
        macro_status_next = grbl.report.status_message;
        grbl.report.status_message = macro_status;
    }
}

// A tool change handed over: when grblHAL has finished it (idle, no tool change pending, nothing queued),
// the spool feeds motioncore again, from where the machine now is.
// An ATC's tool change is a macro (tc.macro: grblHAL reads its lines in place of the sender's), idle for a moment between
// its lines: the spool waits for its end.
static void op_poll (sys_state_t state)
{
    if(state != STATE_IDLE || GC_TOOL_CHANGE || plan_get_current_block() || st_timed_pending() ||
       (mcs.op.kind == McsKind_ToolChange && MACRO_BUSY()))
        return;
    if(mcs.op.kind == McsKind_Probe) {
        // The probe's cycle has run: the spool feeds motioncore again, from where the touch left the machine.
        if(!mc_adapter_set_source(&source))
            return;
        mcs.src_held = true;
        for(uint_fast8_t idx = 0; idx < 3; idx++)
            mcs.prev_nm[idx] = steps_to_nm(sys.position[idx], idx);
        rot_from_machine(mcs.prev_rot);
        mcs.prev_exit = 1e30f;
        op_log("end");
        mcs.op.pending = mcs.op.handed = false;
        if(sys.flags.single_block && !(mcs.op.rec.flags & MCS_FLAG_GOES_ON))
            mcs.sb_hold = true;
        return;
    }
    if(mcs.tool_info && !(mcs.op.tool.flags & MCS_TOOL_INFO)) {
        snprintf(mcs.why, sizeof(mcs.why), "record %lu: a tool change without its tool block", (unsigned long)mcs.op.seq);
        mcs.op.pending = mcs.op.handed = false;
        stop(mcs.why);
        return;
    }
    // Unless the tool changes are automatic ($788), the job waits for the operator's $MCS=RESUME:
    // a tool length typed at a manual tool change runs only after it, and the resume takes it; the resume also brings
    // the machine back to the tool change's point on the path.
    const char *why_not = tool_change_why(false);
    if(!mcs_cfg.tc_auto || why_not) {
        if(mcs.tool_info)
            mcs.tool = mcs.op.tool;
        pause_at_tool_change(why_not);
        return;
    }
    int64_t shift = 0;
    if(mcs.tool_info) {
        // The new tool's stretch: its shift from the tool length set now (a toolsetter, an ATC, the tool table).
        const char *why;
        mcs.tool = mcs.op.tool;
        if((why = tool_shift(&mcs.tool, &shift))) {
            pause_at_tool_change(why);
            return;
        }
    }
    // The tool change left the machine elsewhere (an ATC's rack): back as a resume goes, up, across and down to the
    // tool change's
    // point, not in one line from the rack to the next record's end (seen on the sim).
    if(!at_point(mcs.prev_nm, mcs.prev_rot)) {
        static char text[48];
        const char *w;
        snprintf(text, sizeof(text), "spool: tool %lu is in, back to the path", (unsigned long)mcs.op.value);
        pause_at_op(true, text);
        if((w = pause_command("RESUME")))
            pause_at_tool_change(w);
        return;
    }
    if(mcs.tool_info) {
        if(shift != mcs.shift_nm && fr_spool_event)
            fr_spool_event(3, mcs.op.seq);
        mcs.shift_nm = shift;
        memcpy(mcs_run_tlo, gc_state.modal.tool_length_offset, sizeof(mcs_run_tlo));
    } else if(memcmp(mcs.op.tlo, gc_state.modal.tool_length_offset, sizeof(mcs.op.tlo))) {
        // The spool's positions are machine coordinates the PC computed with the tool it knew: a new tool
        // length offset is not in them. The job stops here.
        snprintf(mcs.why, sizeof(mcs.why), "record %lu: the tool length offset changed in the tool change",
                 (unsigned long)mcs.op.seq);
        mcs.op.pending = mcs.op.handed = false;
        stop(mcs.why);
        return;
    }
    if(!mc_adapter_set_source(&source))
        return;
    mcs.src_held = true;
    for(uint_fast8_t idx = 0; idx < 3; idx++)
        mcs.prev_nm[idx] = (int64_t)llround((double)sys.position[idx] / settings.axis[idx].steps_per_mm * 1e6);
    rot_from_machine(mcs.prev_rot);
    mcs.prev_exit = 1e30f;
    op_log("end");
    mcs.op.pending = mcs.op.handed = false;
    if(sys.flags.single_block && !(mcs.op.rec.flags & MCS_FLAG_GOES_ON))
        mcs.sb_hold = true;
}

// ---- the piece source ---------------------------------------------------------------------------

// The machine's own limits are the ceiling (limit sets per operation, at or below the machine's, come from the PC,
// carried in the pieces). A line may not ask more along its direction than
// grblHAL's settings allow there (each axis's limit over its share of the direction, grblHAL's own rule for a block).
// An arc's tangent turns, and the writer's split of its limits is its own (the curve share), so an arc is held only to
// what the most generous direction in its plane allows (and its helix axis): a ceiling against a spool built for other
// limits, not a check of the writer's arithmetic. 0.1 % for the PC's rounding.
static const char *piece_over (const mc_piece_t *p, const int64_t *from, const int64_t *to, const int64_t *rfrom,
                               const int64_t *rto)
{
    static const char *const name[6] = { "X", "Y", "Z", "A", "B", "C" };
    double len = (double)p->seg.len;

    if(len <= 0.0)
        return NULL;
    for(int what = 0; what < 3; what++) {   // speed, acceleration, jerk
        double ask = what == 0 ? (double)p->seg.v_ceil : what == 1 ? (double)p->seg.a_max : (double)p->seg.j_max;
        if(what == 0 && p->seg.v_ceil >= 1e29f)
            continue;
        double lim[3 + MCS_ROTARY_AXES];
        for(uint_fast8_t idx = 0; idx < 3 + MCS_ROT; idx++)
            lim[idx] = what == 0 ? settings.axis[idx].max_rate / 60.0 : what == 1 ? settings.axis[idx].acceleration / 3600.0 :
                                   settings.axis[idx].jerk / 216000.0;
        if(p->kind == McPiece_Line) {
            // S5: a rotary axis's share in degrees over the same measure, its own limits in degrees
            for(uint_fast8_t k = 0; k < MCS_ROT; k++) {
                uint_fast8_t idx = 3 + k;
                double eps = 1.5 / settings.axis[idx].steps_per_mm + 0.0005;
                double share = fmax(fabs((double)(rto[k] - rfrom[k]) * 1e-6) - eps, 0.0) / len;
                if(share > 1e-9 && ask > lim[idx] / share * 1.001 + 1e-6)
                    return name[idx];
            }
            // The start is where the machine is, on its step grid; the PC may have written from a rounded position
            // (Sender's resume from the status's 3 decimals: a 0.117 mm piece was refused). Each
            // axis's share may differ by about a step and a half over the length, which only matters on short pieces.
            for(uint_fast8_t idx = 0; idx < 3; idx++) {
                double eps = 1.5 / settings.axis[idx].steps_per_mm + 0.0005;
                double share = fmax(fabs((double)(to[idx] - from[idx]) * 1e-6) - eps, 0.0) / len;
                if(share > 1e-9 && ask > lim[idx] / share * 1.001 + 1e-6)
                    return name[idx];
            }
        } else {
            int lin = 3 - p->ax0 - p->ax1;
            double tz = fmin(fabs((double)(to[lin] - from[lin]) * 1e-6) / len, 1.0), tp = sqrt(1.0 - tz * tz);
            if(tp > 1e-9 && ask > hypot(lim[p->ax0], lim[p->ax1]) / tp * 1.001 + 1e-6)
                return lim[p->ax0] < lim[p->ax1] ? name[p->ax0] : name[p->ax1];
            if(tz > 1e-9 && ask > lim[lin] / tz * 1.001 + 1e-6)
                return name[lin];
        }
    }
    return NULL;
}

// The travel check: grblHAL checks its soft limits
// as it parses each G-code line, and a spool's records never pass the parser, so nothing kept a spool inside the
// machine's travel (only Z, at a tool length's shift and at the pause's lift). Each record is checked as it is read,
// ahead of the motion, against grblHAL's own envelope (its soft limits: only axes with soft limits on and homed, as
// grblHAL does): a line's end, an arc's end and the extremes of its sweep in its plane (the helix axis moves evenly
// between its ends), all with the tool length's Z shift applied. A record that would leave the travel ends the job;
// the machine stops before it (held, its queue thrown away). NULL: inside, else the axis.
static const char *travel_over (const mc_piece_t *p, const int64_t *from, const int64_t *to)
{
    static const char *const name[3] = { "X", "Y", "Z" };
    double pt[5][3];
    int n = 0;

    if(!(sys.soft_limits.mask & sys.homed.mask & 0x07))
        return NULL;
    for(int k = 0; k < 3; k++)
        pt[n][k] = (double)to[k] * 1e-6;
    n++;
    if(p->kind == McPiece_Arc) {
        int a = p->ax0, b = p->ax1, l = 3 - a - b;
        double s0 = (double)from[a] * 1e-6 - p->c0, s1 = (double)from[b] * 1e-6 - p->c1;
        double r = hypot(s0, s1), a0 = atan2(s1, s0), sw = p->sweep, span = fabs(sw);
        double l0 = (double)from[l] * 1e-6, l1 = (double)to[l] * 1e-6;
        for(int q = 0; q < 4 && span > 0.0; q++) {          // the sweep's crossings of 0, 90, 180 and 270 degrees
            double th = q * M_PI / 2.0;
            double d = sw > 0.0 ? fmod(th - a0 + 4.0 * M_PI, 2.0 * M_PI) : fmod(a0 - th + 4.0 * M_PI, 2.0 * M_PI);
            if(d <= span) {
                pt[n][a] = p->c0 + r * cos(th);
                pt[n][b] = p->c1 + r * sin(th);
                pt[n][l] = l0 + (l1 - l0) * d / span;
                n++;
            }
        }
    }
    for(int i = 0; i < n; i++)
        for(uint_fast8_t idx = 0; idx < 3; idx++)
            if((sys.soft_limits.mask & sys.homed.mask & bit(idx)) &&
               (pt[i][idx] < (double)sys.work_envelope.min.values[idx] - 1e-6 ||
                pt[i][idx] > (double)sys.work_envelope.max.values[idx] + 1e-6))
                return name[idx];

    return NULL;
}

// ---- keep-out zones (a tool rack) -----------------------------------------------------------------------

// A plugin that keeps the machine out of a place (Sienci's ATCi: the tool rack) hooks grblHAL's travel checks, which a
// spool's records never pass. Of the two hooks, apply_travel_limits takes the move's start as well as its end and
// shortens a
// move that would go in: a straight move from a to b (mm, machine) that comes back with another X or Y end is not allowed
// now. The envelope handed on is without end, so that grblHAL's own part of the hook, the travel, shortens nothing.
static bool keepout_line (const double *a, const double *b)
{
    static const float far = 1e7f;
    float from[N_AXIS], to[N_AXIS];
    work_envelope_t all;

    if(!grbl.apply_travel_limits)
        return false;
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
        from[idx] = idx < 3 ? (float)a[idx] : 0.0f;
        to[idx] = idx < 3 ? (float)b[idx] : 0.0f;
        all.min.values[idx] = -far;
        all.max.values[idx] = far;
    }
    grbl.apply_travel_limits(to, from, &all);

    return fabs((double)to[0] - b[0]) > 0.01 || fabs((double)to[1] - b[1]) > 0.01;
}

// The same for a curve, as n straight moves between its points (at(k): its point at k / n).
#define KEEPOUT_CURVE(n, at) \
    for(int k_ = 1; k_ <= (n); k_++) { \
        double b_[3]; \
        at(b_, (double)k_ / (n)); \
        if(keepout_line(a_, b_)) \
            return true; \
        memcpy(a_, b_, sizeof(a_)); \
    }

static bool keepout_piece (const mc_piece_t *p, const int64_t *from, const int64_t *to)
{
    double a_[3], e[3];

    for(int k = 0; k < 3; k++) {
        a_[k] = (double)from[k] * 1e-6;
        e[k] = (double)to[k] * 1e-6;
    }
    if(p->kind != McPiece_Arc)
        return keepout_line(a_, e);

    int x = p->ax0, y = p->ax1, l = 3 - x - y;
    double s0 = a_[x] - p->c0, s1 = a_[y] - p->c1, r = hypot(s0, s1), a0 = atan2(s1, s0), l0 = a_[l];
    // moves within 0.1 mm of the arc: the plugins' own margin is 0.5 mm
    double dth = r > 0.2 ? 2.0 * acos(1.0 - 0.1 / r) : M_PI / 2.0;
    int n = (int)fmin(ceil(fabs((double)p->sweep) / dth), 1000.0);
    if(n < 1)
        n = 1;
#define ARC_AT(pt, u) do { double th_ = a0 + (double)p->sweep * (u); pt[x] = p->c0 + r * cos(th_); \
                           pt[y] = p->c1 + r * sin(th_); pt[l] = l0 + (e[l] - l0) * (u); } while(0)
    KEEPOUT_CURVE(n, ARC_AT)
#undef ARC_AT

    return false;
}

static int keepout_moves (double len)
{
    return (int)fmin(8.0 + len / 5.0, 200.0);
}

static bool keepout_stop (uint32_t seq)
{
    snprintf(mcs.why, sizeof(mcs.why), "record %lu would enter a keep-out zone (the tool rack)", (unsigned long)seq);
    stop(mcs.why);

    return false;
}

// ---- rotary axes -----------------------------------------------------------------------

// A rotary line's continuation (MCS_CONT_ROTARY): its A, B, C ends into rot. NULL, or why it is refused: a
// continuation that isn't one, an axis the machine doesn't have asked to be anywhere but 0, or an end past what the
// axis's step counter holds (a rotary axis turns without end; its position is still a 32-bit step count).
static const char *rot_read (const mcs_record_t *r, const mcs_record_t *t, int64_t *rot)
{
    if(t->kind != McsKind_Cont || t->aux != MCS_CONT_ROTARY || t->seq != r->seq + 1 || !record_ok(t))
        return "a rotary line without its rotary ends";
    for(uint_fast8_t k = 0; k < MCS_ROTARY_AXES; k++) {
        int64_t e = t->rotary.end[k];
        if(k >= MCS_ROT) {
            if(e != 0)
                return "a rotary axis the machine lacks";
            rot[k] = 0;
            continue;
        }
        double steps = (double)e * 1e-6 * settings.axis[3 + k].steps_per_mm;
        if(!(fabs(steps) < 2.0e9))
            return "a rotary end past its step count";
        rot[k] = e;
    }

    return NULL;
}

// The travel check for the rotary axes (travel_over's rule): only those with grblHAL's soft limits on and homed (a 4th
// axis usually has neither: it turns without end). A line moves each axis evenly between its ends, so the end is enough.
static const char *rot_travel_over (const int64_t *rot)
{
    static const char *const name[MCS_ROTARY_AXES] = { "A", "B", "C" };

    for(uint_fast8_t k = 0; k < MCS_ROT; k++) {
        uint_fast8_t idx = 3 + k;
        double v = (double)rot[k] * 1e-6;
        if((sys.soft_limits.mask & sys.homed.mask & bit(idx)) &&
           (v < (double)sys.work_envelope.min.values[idx] - 1e-6 || v > (double)sys.work_envelope.max.values[idx] + 1e-6))
            return name[k];
    }

    return NULL;
}

// ---- splines ------------------------------------------------------------------

// A spline piece's limits against the machine's (as piece_over for an arc): its tangent turns, so it is held to what the
// most generous direction allows, |(lim_X, lim_Y, lim_Z)|. 0.1 % for the PC's rounding.
static const char *spline_over (const mc_seg *g)
{
    for(int what = 0; what < 3; what++) {
        double ask = what == 0 ? (double)g->v_ceil : what == 1 ? (double)g->a_max : (double)g->j_max, l2 = 0.0;
        if(what == 0 && g->v_ceil >= 1e29f)
            continue;
        for(uint_fast8_t idx = 0; idx < 3; idx++) {
            double l = what == 0 ? settings.axis[idx].max_rate / 60.0 : what == 1 ? settings.axis[idx].acceleration / 3600.0 :
                                   settings.axis[idx].jerk / 216000.0;
            l2 += l * l;
        }
        if(ask > sqrt(l2) * 1.001 + 1e-6)
            return what == 0 ? "the rate" : what == 1 ? "the acceleration" : "the jerk";
    }
    return NULL;
}

// The travel check for a span (travel_over's rule): its control points P0 (nm) and P0 + d[0..2] (mm), each inside
// grblHAL's envelope on the axes with soft limits on and homed. NULL: inside, else the axis.
static const char *spl_travel_over (const int64_t *p0, const double d[3][3])
{
    static const char *const name[3] = { "X", "Y", "Z" };

    if(!(sys.soft_limits.mask & sys.homed.mask & 0x07))
        return NULL;
    for(int i = 0; i < 4; i++)
        for(uint_fast8_t idx = 0; idx < 3; idx++) {
            double v = (double)p0[idx] * 1e-6 + (i ? d[i - 1][idx] : 0.0);
            if((sys.soft_limits.mask & sys.homed.mask & bit(idx)) &&
               (v < (double)sys.work_envelope.min.values[idx] - 1e-6 || v > (double)sys.work_envelope.max.values[idx] + 1e-6))
                return name[idx];
        }

    return NULL;
}

// The span's point and derivative at u, relative to P0 (double, Bernstein form).
static void spl_eval (const double d[3][3], double u, double *pt, double *d1)
{
    double v = 1.0 - u;
    for(int k = 0; k < 3; k++) {
        if(pt)
            pt[k] = 3.0 * v * v * u * d[0][k] + 3.0 * v * u * u * d[1][k] + u * u * u * d[2][k];
        if(d1)
            d1[k] = 3.0 * v * v * d[0][k] + 6.0 * v * u * (d[1][k] - d[0][k]) + 3.0 * u * u * (d[2][k] - d[1][k]);
    }
}

static bool keepout_span (const int64_t *p0, const double d[3][3], double len)
{
    double a_[3], o[3];

    for(int k = 0; k < 3; k++)
        a_[k] = o[k] = (double)p0[k] * 1e-6;
#define SPAN_AT(pt, u) do { spl_eval(d, (u), pt, NULL); for(int k = 0; k < 3; k++) pt[k] += o[k]; } while(0)
    KEEPOUT_CURVE(keepout_moves(len), SPAN_AT)
#undef SPAN_AT

    return false;
}

// Open the span record r (mcs.read + 1) and its continuations: false (nothing read) if they are not all readable yet;
// *bad set (and the job stopped) on a malformed one. A pause's rest (pz.seq) starts at the stop point: the span's part
// not yet run, split at the parameter where the machine stopped (exact for a cubic), and its pieces from there.
static bool spl_open (const mcs_record_t *r, bool *bad)
{
    mcs_record_t t;
    *bad = false;
    if(r->n_cont < 1 || r->n_cont > MCS_SPLINE_CONT || mcs.read + 1 + r->n_cont > mcs.stored)
        goto check;
    mcs.spl.n = 0;
    for(uint32_t k = 0; k < r->n_cont; k++) {
        if(!store_get(mcs.read + 1 + k, &t))
            return false;                                   // its continuations are not here yet
        if(t.seq != r->seq + 1 + k || t.kind != McsKind_Cont || t.aux != MCS_CONT_SPLINE || !record_ok(&t) ||
           t.spline_tail.n_pieces < 1 || t.spline_tail.n_pieces > 2)
            goto check;
        if(k == 0) {
            mcs.spl.v_prog = t.spline_tail.v_prog;
            mcs.spl.v_exit = t.spline_tail.v_exit;
        }
        for(uint32_t e = 0; e < t.spline_tail.n_pieces; e++) {
            const mcs_piece_t *q = &t.spline_tail.piece[e];
            if(!(q->len > 0.0f) || !(q->v_ceil > 0.0f) || !(q->a_max > 0.0f) || !(q->j_max > 0.0f))
                goto check;
            mcs.spl.piece[mcs.spl.n++] = *q;
        }
    }
    {
        int64_t p0[3];
        memcpy(p0, mcs.prev_nm, sizeof(p0));
        for(int k = 0; k < 3; k++) {
            mcs.spl.end[k] = r->spline.end[k] + (k == Z_AXIS ? mcs.shift_nm : 0);
            mcs.spl.d[0][k] = (double)r->spline.c1[k] * 1e-6;
            mcs.spl.d[1][k] = (double)r->spline.c2[k] * 1e-6;
        }
        mcs.spl.len = 0.0;
        for(uint32_t q = 0; q < mcs.spl.n; q++)
            mcs.spl.len += (double)mcs.spl.piece[q].len;
        bool rest = pz.seq && r->seq == pz.seq && pz.u > 0.0 && pz.span_ok;
        if(!rest && r->seq == mcs.rest.seq)
            mcs.rest.seq = 0;
        if(rest) {
            // The span's start with the Z shift the rest runs with: a tool length taken in the pause moves the whole
            // span, its start too (else Z bends by the difference inside it; found in testing).
            int64_t s0[3] = { pz.span_p0[0], pz.span_p0[1], pz.span_p0[2] + mcs.shift_nm - pz.shift_at };
            mcs.rest.seq = r->seq;
            mcs.rest.u = pz.u;
            memcpy(mcs.rest.p0, s0, sizeof(s0));
            // The span as written ran from s0; the machine stopped at the fraction pz.u of its length. Its
            // parameter there by the board's own measure (mc_curve.h), then the part after it.
            double full[3][3], pt[3], du[3], de[3];
            for(int k = 0; k < 3; k++) {
                full[0][k] = mcs.spl.d[0][k];
                full[1][k] = mcs.spl.d[1][k];
                full[2][k] = (double)(mcs.spl.end[k] - s0[k]) * 1e-6;
            }
            mc_bez z;
            mc_bez_init(&z, full[0], full[1], full[2]);
            double u = (double)mc_bez_u(&z, (mc_real)pz.u, 0.0f, NULL);
            spl_eval(full, u, pt, du);
            spl_eval(full, 1.0, NULL, de);
            double h = (1.0 - u) / 3.0;
            for(int k = 0; k < 3; k++) {
                double o = (double)(p0[k] - s0[k]) * 1e-6;     // the stop point from the old P0
                mcs.spl.d[0][k] = pt[k] + h * du[k] - o;
                mcs.spl.d[1][k] = full[2][k] - h * de[k] - o;
            }
            // its pieces from the stop point on
            double skip = pz.u * mcs.spl.len;
            uint32_t w = 0;
            for(uint32_t q = 0; q < mcs.spl.n; q++) {
                mcs_piece_t pc = mcs.spl.piece[q];
                if(skip >= (double)pc.len) {
                    skip -= (double)pc.len;
                    continue;
                }
                pc.len = (float)((double)pc.len - skip);
                skip = 0.0;
                mcs.spl.piece[w++] = pc;
            }
            mcs.spl.n = w;
            mcs.spl.len = 0.0;
            for(uint32_t q = 0; q < mcs.spl.n; q++)
                mcs.spl.len += (double)mcs.spl.piece[q].len;
        }
        for(int k = 0; k < 3; k++)
            mcs.spl.d[2][k] = (double)(mcs.spl.end[k] - p0[k]) * 1e-6;
        {
            // The travel check (travel_over): a Bezier span lies inside its control points' hull, so the span is
            // inside the travel when P0..P3 are.
            const char *axis = spl_travel_over(p0, mcs.spl.d);
            if(axis) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu would leave the travel on %s ($130-$132): rebuild "
                         "the spool", (unsigned long)r->seq, axis);
                stop(mcs.why);
                *bad = true;
                return false;
            }
            if(keepout_span(p0, mcs.spl.d, mcs.spl.len)) {
                *bad = true;
                return keepout_stop(r->seq);
            }
        }
        if(r->seq == pz.seq)
            pz.seq = 0;                                     // the rest, if it was this one, is on its way
        memcpy(mcs.spl.p0, p0, sizeof(p0));
        for(uint_fast8_t idx = 0; idx < 3 && !mcs.spl.acc; idx++)
            mcs.spl.at[idx] = nm_to_steps(p0[idx], idx);
        memcpy(mcs.prev_nm, mcs.spl.end, sizeof(mcs.prev_nm));
        mcs.spl.seq = r->seq;
        mcs.spl.ovr = r->flags & MCS_FLAG_OVR_MASK;
        mcs.spl.joined = (r->aux & MCS_SPLINE_JOINED) != 0;
        mcs.spl.goes_on = (r->flags & MCS_FLAG_GOES_ON) != 0;
        mcs.spl.next = 0;
        mcs.spl.done = 0.0;
        mcs.spl.sent = false;
        mcs.spl.open = true;
        mcs.read += 1 + r->n_cont;
        if(mcs.spl.n == 0 || !(mcs.spl.len > 0.0)) {     // nothing left of it (a rest at its very end)
            mcs.spl.open = false;
            if(mcs.spl.acc) {
                *bad = true;
                stop("a joined spline piece runs into an empty span");
            }
            mcs.prev_exit = mcs.spl.v_exit;
        }
        return true;
    }
check:
    if(mcs.read + 1 + r->n_cont > mcs.stored && r->n_cont >= 1 && r->n_cont <= MCS_SPLINE_CONT)
        return false;                                       // its continuations are not written yet
    *bad = true;
    snprintf(mcs.why, sizeof(mcs.why), "record %lu: bad spline record", (unsigned long)r->seq);
    stop(mcs.why);
    return false;
}

// The open span's next item: its geometry first (when the adapter has room), then its pieces, one per call; a piece
// whose span is JOINED gathers on into the next record. 1: *p handed; 0: nothing now; -1: the span is done (read on).
static int spl_next (mc_piece_t *p)
{
    if(!mcs.spl.sent) {
        if(mc_adapter_span_room() == 0)
            return 0;
        memset(p, 0, sizeof(*p));
        p->kind = McPiece_Span;
        memcpy(p->span.p0, mcs.spl.p0, sizeof(p->span.p0));
        memcpy(p->span.d, mcs.spl.d, sizeof(p->span.d));
        p->span.len = mcs.spl.len;
        p->span.tag = mcs.spl.seq;
        p->tag = mcs.spl.seq;
        mcs.spl.sent = true;
        mcs.spl.n_spans++;
        if(mcs.spl.acc)
            mcs.spl.back++;
        return 1;
    }
    if(mcs.spl.next >= mcs.spl.n) {
        mcs.spl.open = false;
        return -1;
    }
    const mcs_piece_t *q = &mcs.spl.piece[mcs.spl.next];
    if(!mcs.spl.acc) {
        memset(&mcs.spl.seg, 0, sizeof(mcs.spl.seg));
        mcs.spl.seg.len = q->len;
        mcs.spl.seg.v_ceil = q->v_ceil;
        mcs.spl.seg.a_max = q->a_max;
        mcs.spl.seg.j_max = q->j_max;
        mcs.spl.seg.v_prog = mcs.spl.v_prog;
        mcs.spl.seg.v_exit = 1e30f;
        mcs.spl.seg.ovr = mcs.spl.ovr;
        mcs.spl.d0 = mcs.spl.done;
        mcs.spl.u0 = mcs.spl.done / mcs.spl.len;
        mcs.spl.back = 0;
        mcs.spl.tag = mcs.spl.seq;
        mcs.spl.v_join = mcs.prev_exit;                     // the pinch at its start
        mcs.prev_exit = 1e30f;
        mcs.spl.acc = true;
    } else {
        if(q->v_ceil != mcs.spl.seg.v_ceil || q->a_max != mcs.spl.seg.a_max || q->j_max != mcs.spl.seg.j_max ||
           mcs.spl.v_prog != mcs.spl.seg.v_prog || mcs.spl.ovr != mcs.spl.seg.ovr) {
            snprintf(mcs.why, sizeof(mcs.why), "record %lu: a joined spline piece changes its limits",
                     (unsigned long)mcs.spl.seq);
            stop(mcs.why);
            return 0;
        }
        mcs.spl.seg.len += q->len;
    }
    mcs.spl.done += (double)q->len;
    mcs.spl.next++;
    bool last = mcs.spl.next == mcs.spl.n;
    if(last && mcs.spl.joined) {
        mcs.spl.open = false;                               // gather on into the next record
        return -1;
    }
    mcs.spl.acc = false;
    memset(p, 0, sizeof(*p));
    p->kind = McPiece_Spline;
    p->seg = mcs.spl.seg;
    p->v_join = mcs.spl.v_join;
    p->tag = mcs.spl.tag;
    p->span_back = mcs.spl.back;
    p->d0 = mcs.spl.d0;
    int64_t end[3];
    if(last) {
        memcpy(end, mcs.spl.end, sizeof(end));
        mcs.prev_exit = mcs.spl.v_exit;                     // the pinch at the span's end goes with the next piece
    } else {
        // where the piece ends inside the span, by the board's own measure (the adapter's)
        mc_bez z;
        mc_real b[3];
        mc_bez_init(&z, mcs.spl.d[0], mcs.spl.d[1], mcs.spl.d[2]);
        mc_bez_point(&z, mc_bez_u(&z, (mc_real)(mcs.spl.done / mcs.spl.len), 0.0f, NULL), b);
        for(int k = 0; k < 3; k++)
            end[k] = mcs.spl.p0[k] + (int64_t)llround((double)b[k] * 1e6);
    }
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        p->end[idx] = idx < 3 ? nm_to_steps(end[idx], idx) : idx < 3 + MCS_ROT ? nm_to_steps(mcs.prev_rot[idx - 3], idx)
                                                                              : sys.position[idx];
    const char *what = spline_over(&p->seg);
    if(what) {
        snprintf(mcs.why, sizeof(mcs.why), "record %lu asks more than %s allows: rebuild the spool",
                 (unsigned long)mcs.spl.seq, what);
        stop(mcs.why);
        return 0;
    }
    memcpy(mcs.spl.at, p->end, sizeof(mcs.spl.at));
    protect_piece(p, mcs.spl.seq);
    attach_outputs(p);
    mcs.spl.n_pieces++;
    if(last && sys.flags.single_block && !mcs.spl.goes_on)
        mcs.sb_hold = true;                                 // single block: the program line's end (the writer marks
                                                            // every span of a spline but its last GOES_ON)
    return 1;
}

// ---- axis curves (tool-tip control; the layout and the limit rules are mc_axcurve.h's) -------------------------

// A row of the machine's tool table (grblHAL's own interface: whichever plugin has the table), its Z offset into *z (0: no
// length yet). False if the tool is not in it. Expatria's file table answers for a tool it doesn't have with an empty row
// that has no name (NULL; a row of the file has at least ""), so a row with nothing at all in it is no row.
static bool table_row (uint32_t id, float *z)
{
    tool_table_entry_t *e;

    if(!grbl.tool_table.n_tools || !grbl.tool_table.get_tool || !(e = grbl.tool_table.get_tool((tool_id_t)id)) || !e->data ||
       (uint32_t)e->data->tool_id != id)
        return false;
    *z = e->data->offset.values[Z_AXIS];
    if(e->name || e->pocket > 0 || e->data->radius != 0.0f)
        return true;
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        if(e->data->offset.values[idx] != 0.0f)
            return true;

    return false;
}

#define TABLE_EPS 0.0015f           // mm: the file has 3 decimals

// The tools the header h names, in its continuations from record i (0 the header) on, against the machine's table:
// each is there, with the length the job was made with. One without a length is measured as the tool change loads it.
// NULL, or why the job doesn't start.
static const char *tools_header (const mcs_record_t *h, uint32_t i)
{
    static char why[128];
    mcs_record_t t;
    bool reset;

    mcs.tools = false;
    for(; i <= h->n_cont; i++) {
        if(!record_get(i, &t, &reset))
            return reset ? "reset" : "the job's tool list has not arrived";
        if(!record_ok(&t) || t.seq != i + 1 || t.kind != McsKind_Cont || t.aux != MCS_CONT_TOOLS)
            return "this spool's header has more than this console knows";
        for(uint_fast8_t k = 0; k < sizeof(t.tools.row) / sizeof(t.tools.row[0]); k++) {
            unsigned long id = t.tools.row[k].id;
            float tlo = t.tools.row[k].tlo, z;
            if(t.tools.row[k].id == MCS_TOOLS_NONE)
                continue;
            if(!grbl.tool_table.n_tools)
                return "the job names its tools, and this machine has no tool table";
            if(!table_row(t.tools.row[k].id, &z)) {
                snprintf(why, sizeof(why), "tool %lu is not in the machine's tool table", id);
                return why;
            }
            if(z != 0.0f && isfinite(tlo) && fabsf(z - tlo) > TABLE_EPS) {
                snprintf(why, sizeof(why), "tool %lu's length is %s in the machine's tool table, %s in the job: make the job again",
                         id, mc_fstr((double)z, 3), mc_fstr((double)tlo, 3));
                return why;
            }
            mcs.tools = true;
        }
    }

    return NULL;
}

// After a tool change (by_hand: the operator's RESUME, who may have finished it by hand): why the job can't go on, or NULL.
static const char *tool_change_why (bool by_hand)
{
    static char why[96];
    unsigned long want = (unsigned long)mcs.op.value, in = gc_state.tool ? (unsigned long)gc_state.tool->tool_id : 0;
    float z;

    if(!by_hand && mcs.op.failed)
        snprintf(why, sizeof(why), "the tool change macro failed, error:%d", (int)mcs.op.failed);
    // With a tool table but no tc.macro, an M6 to a tool that isn't in it does nothing: the old tool is still in.
    // (M6T0 does nothing by
    // default; with $341 at "ignore M6" the operator has said so.)
    else if(!by_hand && !mcs.op.acted && want && want != mcs.op.was &&
            !(settings.tool_change.mode == ToolChange_Ignore && hal.tool.atc_get_state() == ATC_None))
        snprintf(why, sizeof(why), "nothing was done for the tool change (no tc.macro?): put tool %lu in", want);
    else if(in != want)
        snprintf(why, sizeof(why), "tool %lu is loaded, the job asked for %lu (M61Q%lu once it is in)", in, want, want);
    else if(!mcs.tools || !want)
        return NULL;
    else if(!table_row(want, &z))
        snprintf(why, sizeof(why), "tool %lu is not in the machine's tool table", want);
    else if(z == 0.0f)
        snprintf(why, sizeof(why), "tool %lu has no length in the tool table: measure it", want);
    else if(fabsf(z - gc_state.modal.tool_length_offset[Z_AXIS]) > TABLE_EPS)
        snprintf(why, sizeof(why), "the length set is not tool %lu's in the tool table (G43H%lu)", want, want);
    else
        return NULL;

    return why;
}

// The table's changes are told to the sender, whoever makes them (G10 L1, a macro's measurement): [MCS:TOOL|t=5|z=-12.345].
// A plugin's own commands that write the file themselves ($TTREG, $TTDEL, pockets) don't pass here.
static set_tool_data_ptr table_next_set;

#if GRBL_BUILD >= 20261107
static bool table_set (tool_data_t *tool, bool persist)
{
    bool ok = table_next_set(tool, persist);
#else
static bool table_set (tool_data_t *tool)
{
    bool ok = table_next_set(tool);
#endif
    if(ok && tool) {
        static char line[48];
        snprintf(line, sizeof(line), "[MCS:TOOL|t=%lu|z=%s]" ASCII_EOL, (unsigned long)tool->tool_id,
                 mc_fstr((double)tool->offset.values[Z_AXIS], 3));
        hal.stream.write_all(line);
    }

    return ok;
}

// A header's continuations: a version 2 spool has the machine's first (aux 6), in a layout this console reads, for axes it
// has; either version may then have its tools (aux 8); one this console doesn't know is refused, as it may matter.
// NULL, or why.
static const char *axc_header (const mcs_record_t *h, bool *axc)
{
    mcs_record_t t;
    bool reset;

    *axc = false;
    if(h->header.version == MCS_VERSION)
        return tools_header(h, 1);
    if(h->header.version != MCS_VERSION_AXCURVE)
        return "spool format version";
    if(h->n_cont < 1)
        return "a spool with axis curves without its machine record";
    if(!record_get(1, &t, &reset))
        return reset ? "reset" : "the machine record has not arrived";
    if(!record_ok(&t) || t.seq != 2 || t.kind != McsKind_Cont || t.aux != MCS_CONT_MACHINE)
        return "a spool with axis curves without its machine record";
    if(t.machine.layout != MCS_AXC_LAYOUT)
        return "this spool's axis curves have a layout this console doesn't read (it reads " MCS_AXC_LAYOUTS ")";
    for(uint_fast8_t k = 0; k < 3; k++)
        if(t.machine.slot[k] && (t.machine.slot[k] < 3 || t.machine.slot[k] >= 3 + MCS_ROT))
            return "this spool turns an axis the machine doesn't have";
    *axc = true;
    return tools_header(h, 2);
}

static void axc_limits (mcs_axc_lim_t *m, double *half)
{
    m->n = 3 + MCS_ROT;
    for(uint_fast8_t idx = 0; idx < 3 + MCS_ROT; idx++) {
        m->v[idx] = settings.axis[idx].max_rate / 60.0;
        m->a[idx] = settings.axis[idx].acceleration / 3600.0;
        m->j[idx] = settings.axis[idx].jerk / 216000.0;
        half[idx] = 0.5 / settings.axis[idx].steps_per_mm;
    }
}

static bool keepout_axc (const mcs_axc_t *c)
{
    double a_[3];

    for(int k = 0; k < 3; k++)
        a_[k] = (double)c->p0[k] * 1e-6;
#define AXC_AT(pt, u) do { for(int k = 0; k < 3; k++) pt[k] = (double)c->p0[k] * 1e-6 + mcs_axc_at(c->d, k, (u)); } while(0)
    KEEPOUT_CURVE(keepout_moves(c->len), AXC_AT)
#undef AXC_AT

    return false;
}

// Read the axis curve r (record mcs.read + 1) and check it: false, nothing taken, while its continuations aren't here or
// after a refusal (the job stopped). The piece a pause stopped in is read again as the rest of the same curve.
static bool axc_open (const mcs_record_t *r)
{
    static const char *const name[MCS_AXC_AXES] = { "X", "Y", "Z", "A", "B", "C" };
    static const char *const asks[3] = { "speed", "acceleration", "jerk" };
    mcs_record_t rot, lim;
    mcs_axc_t *c = &mcs.axc.c;
    mcs_axc_lim_t m;
    int64_t at[MCS_AXC_AXES], from[MCS_AXC_AXES];
    double half[MCS_AXC_AXES];
    const char *why = NULL;

    if(!mcs.axc.job)
        why = "an axis curve in a version 1 spool";
    else if(r->n_cont != MCS_AXC_RECORDS - 1)
        why = "an axis curve without its two continuations";
    else if(mcs.read + MCS_AXC_RECORDS > mcs.stored || !store_get(mcs.read + 1, &rot) || !store_get(mcs.read + 2, &lim))
        return false;
    else if(rot.seq != r->seq + 1 || lim.seq != r->seq + 2 || !record_ok(&rot) || !record_ok(&lim))
        why = "bad axis curve record";
    if(!why) {
        memcpy(at, mcs.prev_nm, sizeof(mcs.prev_nm));
        memcpy(at + 3, mcs.prev_rot, sizeof(mcs.prev_rot));
        bool rest = pz.seq && r->seq == pz.seq && pz.axc_ok;
        memcpy(from, at, sizeof(from));
        if(rest) {
            if(mcs.axc.rest_seq == r->seq)                  // the adapter held a rest: its start and fraction are the
                                                            // rest's
                mcs.axc.rest_u += (1.0 - mcs.axc.rest_u) * pz.u;
            else {
                mcs.axc.rest_seq = r->seq;
                mcs.axc.rest_u = pz.u;
                mcs.axc.rest_shift = pz.shift_at;
                memcpy(mcs.axc.rest_p0, pz.axc_p0, sizeof(from));
            }
            memcpy(from, mcs.axc.rest_p0, sizeof(from));
            from[Z_AXIS] += mcs.shift_nm - mcs.axc.rest_shift;     // the whole curve moves with a new tool length
        }
        why = mcs_axc_read(r, &rot, &lim, from, mcs.shift_nm, 3 + MCS_ROT, c);
        if(!why && rest)
            mcs_axc_rest(c, mcs.axc.rest_u, at);
    }
    if(why) {
        snprintf(mcs.why, sizeof(mcs.why), "record %lu: %s", (unsigned long)r->seq, why);
        stop(mcs.why);
        return false;
    }
    if(c->len > 1e-9) {
        int k = -1, what = 0;
        for(int i = 0; i < 3 + MCS_ROT; i++) {              // the travel (travel_over's rule); a curve lies inside its hull
            double lo, hi;
            mcs_axc_reach(c, i, &lo, &hi);
            if((sys.soft_limits.mask & sys.homed.mask & bit(i)) && (lo < (double)sys.work_envelope.min.values[i] - 1e-6 ||
                                                                   hi > (double)sys.work_envelope.max.values[i] + 1e-6)) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu would leave the travel on %s ($130-$135): rebuild "
                         "the spool", (unsigned long)r->seq, name[i]);
                stop(mcs.why);
                return false;
            }
            if(i >= 3 && !(fmax(fabs(lo), fabs(hi)) * settings.axis[i].steps_per_mm < 2.0e9)) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu: a rotary end past its step count", (unsigned long)r->seq);
                stop(mcs.why);
                return false;
            }
        }
        if(keepout_axc(c))
            return keepout_stop(r->seq);
        axc_limits(&m, half);
        if((k = mcs_axc_over(c, &m, half, &what)) >= 0) {
            snprintf(mcs.why, sizeof(mcs.why), "record %lu asks more %s of %s than its $ limits allow: rebuild the spool",
                     (unsigned long)r->seq, asks[what], name[k]);
            stop(mcs.why);
            return false;
        }
    }
    if(r->seq == pz.seq)
        pz.seq = 0;                                         // the rest, if it was this one, is on its way
    memcpy(mcs.prev_nm, c->end, sizeof(mcs.prev_nm));
    memcpy(mcs.prev_rot, c->end + 3, sizeof(mcs.prev_rot));
    mcs.read += MCS_AXC_RECORDS;
    if(c->len > 1e-9) {
        mcs.axc.seq = r->seq;
        mcs.axc.flags = r->flags;
        mcs.axc.open = true;
        mcs.axc.sent = false;
    } else
        mcs.prev_exit = c->v_exit;                          // stopped at its very end: nothing left of it
    return true;
}

// The open curve's next item: its geometry when the adapter has room, then its piece. false: nothing now.
static bool axc_next (mc_piece_t *p)
{
    const mcs_axc_t *c = &mcs.axc.c;
    bool *sent = &mcs.axc.sent;

    memset(p, 0, sizeof(*p));
    p->tag = mcs.axc.seq;
    if(!*sent) {
        if(mc_adapter_span_room() == 0)
            return false;
        p->kind = McPiece_AxSpan;
        for(uint_fast8_t idx = 0; idx < N_AXIS && idx < MCS_AXC_AXES; idx++) {
            p->axc.p0[idx] = c->p0[idx];
            for(uint_fast8_t i = 0; i < 3; i++)
                p->axc.d[i][idx] = c->d[i][idx];
        }
        p->axc.len = c->len;
        p->axc.tag = mcs.axc.seq;
        return *sent = true;
    }
    p->kind = McPiece_Axes;
    p->seg.len = (mc_real)c->len;
    p->seg.v_ceil = c->v_ceil;
    p->seg.a_max = c->a_max;
    p->seg.j_max = c->j_max;
    p->seg.v_prog = c->v_prog;
    p->seg.v_exit = 1e30f;
    p->seg.ovr = mcs.axc.flags & MCS_FLAG_OVR_MASK;
    p->v_join = mcs.prev_exit;
    mcs.prev_exit = c->v_exit;
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        p->end[idx] = idx < 3 + MCS_ROT ? nm_to_steps(c->end[idx], idx) : sys.position[idx];
    protect_piece(p, mcs.axc.seq);
    attach_outputs(p);
    mcs.axc.n++;
    mcs.axc.open = *sent = false;
    if(sys.flags.single_block && !(mcs.axc.flags & MCS_FLAG_GOES_ON))
        mcs.sb_hold = true;
    return true;
}

static bool source_next (mc_piece_t *p)
{
    mcs_record_t rec, tail;

    if(mcs.phase != Mcs_Run || mcs.sb_hold)
        return false;                                       // an ended job hands out nothing more; single
                                                            // block: nothing after a line until $MCS=STEP
    if(attach_wait())
        return false;
    if(mcs.axc.open)
        return axc_next(p);
    if(mcs.spl.open) {
        int got = spl_next(p);
        if(got >= 0)
            return got == 1;
    }
    while(mcs.read < mcs.stored && !mcs.op.pending) {
        if(!store_get(mcs.read, &rec))
            return false;                                   // written, not readable yet
        const mcs_record_t *r = &rec;                       // record seq mcs.read + 1

        if(r->seq != mcs.read + 1 || !record_ok(r)) {
            stop("bad record");
            return false;
        }
        if(mcs.spl.acc && r->kind != McsKind_Spline && r->kind != McsKind_Cont) {
            snprintf(mcs.why, sizeof(mcs.why), "record %lu: a joined spline piece runs into no spline", (unsigned long)r->seq);
            stop(mcs.why);
            return false;
        }
        if((r->kind == McsKind_Line || r->kind == McsKind_Arc || r->kind == McsKind_Spline || r->kind == McsKind_AxCurve) &&
           attach_wait())
            return false;
        if(r->kind == McsKind_AxCurve) {                    // S6
            if(!axc_open(r))
                return false;
            if(!mcs.axc.open)
                continue;
            return axc_next(p);
        }
        if(r->kind == McsKind_Spline) {                     // S4
            if(r->flags & MCS_FLAG_ROTARY) {
                stop("a spline that turns a rotary axis isn't on the spool");   // S5: lines only
                return false;
            }
            bool bad;
            if(!spl_open(r, &bad))
                return false;
            if(!mcs.spl.open)
                continue;
            int got = spl_next(p);
            if(got >= 0)
                return got == 1;
            continue;
        }
        if(r->kind == McsKind_Header || r->kind == McsKind_Cont) {
            mcs.read++;
            continue;
        }
        if(r->kind == McsKind_Message) {
            // (MSG,...): its text in this record and up to 2 continuations; it waits for the next motion piece
            if(r->aux < 1 || r->aux > MCS_MSG_MAX || r->n_cont != (r->aux - 1) / 48) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu: bad message record", (unsigned long)r->seq);
                stop(mcs.why);
                return false;
            }
            if(mcs.read + 1 + r->n_cont > mcs.stored)
                return false;                               // its continuations are not here yet
            if(msg_head - msg_tail >= MSG_Q || msg_wr - msg_rd + r->aux > MSG_BYTES)
                return false;                               // the ring is full: on when the oldest has been shown
            uint32_t len = r->aux;
            char text[MCS_MSG_MAX];
            memcpy(text, r->raw, len < 48 ? len : 48);
            for(uint32_t k = 1; k <= r->n_cont; k++) {
                if(!store_get(mcs.read + k, &tail))
                    return false;
                if(tail.seq != r->seq + k || tail.kind != McsKind_Cont || tail.aux != MCS_CONT_TEXT || !record_ok(&tail)) {
                    snprintf(mcs.why, sizeof(mcs.why), "record %lu: a message without its text", (unsigned long)r->seq);
                    stop(mcs.why);
                    return false;
                }
                uint32_t n = len - 48 * k;
                memcpy(text + 48 * k, tail.raw, n < 48 ? n : 48);
            }
            typeof(msg_q[0]) *e = &msg_q[msg_head % MSG_Q];
            e->state = 1;
            e->len = (uint16_t)len;
            e->at = msg_wr;
            for(uint32_t k = 0; k < len; k++) {             // a [MSG:] line: printable ASCII, no closing bracket
                char c = text[k];
                msg_text[(msg_wr + k) % MSG_BYTES] = (c < 0x20 || c > 0x7E || c == ']') ? '?' : c;
            }
            msg_wr += len;
            msg_head++;
            mcs.read += 1 + r->n_cont;
            continue;
        }
        if(r->kind == McsKind_End) {
            if(mcs.spl.acc) {
                stop("a joined spline piece runs into the end");
                return false;
            }
            if(mcs.out_n) {
                stop("synchronised outputs with no move after them before the end");
                return false;
            }
            mcs.read++;
            mcs.end_seen = true;
            return false;
        }
        if((r->kind >= McsKind_Spindle && r->kind <= McsKind_Probe) || r->kind == McsKind_ProgramStop ||
           r->kind == McsKind_Output || r->kind == McsKind_GCode) {
            if(!op_valid(r)) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu: bad non-motion record", (unsigned long)r->seq);
                stop(mcs.why);
                return false;
            }
            if(r->kind == McsKind_GCode) {
                // its text whole before it is taken (the continuations right after it)
                if(mcs.read + 1 + r->n_cont > mcs.stored)
                    return false;
                int got = gcode_text(r);
                if(got <= 0) {
                    if(got < 0)
                        stop(mcs.why);
                    return false;
                }
                mcs.read += r->n_cont;
            }
            mcs.read++;
            if(r->kind == McsKind_Output && (r->aux & MCS_OUTPUT_SYNC)) {
                // M62/M63: switched as the next motion record starts (it rides with that record's first piece)
                if(mcs.out_n >= 2) {
                    snprintf(mcs.why, sizeof(mcs.why), "record %lu: more than 2 synchronised outputs before a move",
                             (unsigned long)r->seq);
                    stop(mcs.why);
                    return false;
                }
                if(MCS_OUTPUT_PORT(r->aux) >= hal.port.num_digital_out) {
                    snprintf(mcs.why, sizeof(mcs.why), "record %lu: output %lu does not exist", (unsigned long)r->seq,
                             (unsigned long)MCS_OUTPUT_PORT(r->aux));
                    stop(mcs.why);
                    return false;
                }
                mcs.out_port[mcs.out_n] = MCS_OUTPUT_PORT(r->aux);
                mcs.out_on[mcs.out_n++] = r->op.value != 0.0f;
                mcs.n_output++;
                continue;
            }
            if(op_changes_nothing(r)) {
                mcs.n_unchanged++;
                continue;
            }
            mcs.op.pending = true;                          // motion stops at its point (nothing after it yet)
            mcs.op.handed = false;
            mcs.op.kind = r->kind;
            mcs.op.seq = r->seq;
            mcs.op.aux = r->aux;
            mcs.op.value = r->op.value;
            mcs.op.tool = r->op.tool;
            mcs.op.rec = *r;
            return false;
        }
        if(r->kind != McsKind_Line && r->kind != McsKind_Arc) {
            stop("record kind not run yet");
            return false;
        }
        // S5: a line record may carry rotary ends in its one continuation; an arc keeps the rotary
        // axes where the previous record left them.
        bool rot = (r->flags & MCS_FLAG_ROTARY) != 0;
        if(rot && r->kind != McsKind_Line) {
            stop("an arc that turns a rotary axis isn't on the spool");
            return false;
        }
        if(rot && r->n_cont != 1) {
            stop("a rotary line without its one continuation");
            return false;
        }
        if((r->kind == McsKind_Arc || rot) &&
           (mcs.read + 1 + r->n_cont > mcs.stored || !store_get(mcs.read + 1, &tail)))
            return false;                                   // its continuations are not here yet
        int64_t rot_end[MCS_ROTARY_AXES];
        memcpy(rot_end, mcs.prev_rot, sizeof(rot_end));
        if(rot) {
            const char *why = rot_read(r, &tail, rot_end);
            if(why) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu: %s", (unsigned long)r->seq, why);
                stop(mcs.why);
                return false;
            }
        }

        memset(p, 0, sizeof(*p));
        p->tag = r->seq;
        p->v_join = mcs.prev_exit;                          // the previous record's pinch
        p->seg.v_exit = 1e30f;                              // this one's goes with the next piece
        p->seg.ovr = r->flags & MCS_FLAG_OVR_MASK;

        // The stretch's Z shift (a tool length taken after the PC wrote it): one exact addition per record.
        int64_t end[3];
        memcpy(end, r->kind == McsKind_Line ? r->line.end : r->arc.end, sizeof(end));
        end[2] += mcs.shift_nm;
        // The record a pause stopped in is read again from the stop point: a line's rest is the straight line from
        // there; an arc's rest is the part of its sweep not yet run (below).
        bool rest = pz.seq && r->seq == pz.seq;
        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
            p->end[idx] = idx < 3 ? nm_to_steps(end[idx], idx) : idx < 3 + MCS_ROT ? nm_to_steps(rot_end[idx - 3], idx)
                                                                                  : sys.position[idx];

        if(r->kind == McsKind_Line) {
            // the piece's measure: grblHAL's for a block with rotary axes, degrees counted as mm
            double d2 = 0.0;
            for(int k = 0; k < 3; k++) {
                double d = (double)(end[k] - mcs.prev_nm[k]) * 1e-6;
                d2 += d * d;
            }
            for(int k = 0; k < MCS_ROTARY_AXES; k++) {
                double d = (double)(rot_end[k] - mcs.prev_rot[k]) * 1e-6;
                d2 += d * d;
            }
            mcs.n_rotary += rot;
            p->kind = McPiece_Line;
            p->seg.len = (mc_real)sqrt(d2);
            p->seg.v_prog = r->line.v_prog;
            p->seg.v_ceil = r->line.v_ceil;
            p->seg.a_max = r->line.a_max;
            p->seg.j_max = r->line.j_max;
            mcs.prev_exit = r->line.v_exit;
            mcs.read += 1 + (rot ? r->n_cont : 0);
        } else {
            const mcs_record_t *t = &tail;
            if(r->n_cont < 1 || t->kind != McsKind_Cont || t->aux != MCS_CONT_ARC || !record_ok(t) ||
               t->arc_tail.n_pieces < 1) {
                stop("arc without its pieces");
                return false;
            }
            static const uint8_t plane[3][3] = { { 0, 1, 2 }, { 2, 0, 1 }, { 1, 2, 0 } };   // ax0, ax1, linear
            uint_fast8_t pl = r->aux & MCS_ARC_PLANE_MASK;
            if(pl > 2) {
                stop("bad arc plane");
                return false;
            }
            p->kind = McPiece_Arc;
            p->ax0 = plane[pl][0];
            p->ax1 = plane[pl][1];
            p->c0 = (double)(r->arc.centre[0] + (p->ax0 == Z_AXIS ? mcs.shift_nm : 0)) * 1e-6;
            p->c1 = (double)(r->arc.centre[1] + (p->ax1 == Z_AXIS ? mcs.shift_nm : 0)) * 1e-6;
            double a0 = atan2((double)mcs.prev_nm[p->ax1] * 1e-6 - p->c1, (double)mcs.prev_nm[p->ax0] * 1e-6 - p->c0);
            double a1 = atan2((double)end[p->ax1] * 1e-6 - p->c1, (double)end[p->ax0] * 1e-6 - p->c0);
            double turns = (double)(r->aux >> MCS_ARC_TURNS_SHIFT), sw = a1 - a0;
            if(r->aux & MCS_ARC_CW) {
                while(sw >= 0.0) sw -= 2.0 * M_PI;
                sw -= turns * 2.0 * M_PI;
            } else {
                while(sw <= 0.0) sw += 2.0 * M_PI;
                sw += turns * 2.0 * M_PI;
            }
            // S1: one ceiling piece per arc (its length is the arc's, helix included)
            p->seg.len = t->arc_tail.piece[0].len;
            if(rest && (pz.u > 0.0 || pz.arc_left < 1.0)) {
                // From the stop point the angle to the end is known only up to whole turns: the rest is the sweep
                // not yet run (motioncore's own measure of how far along the machine was), set to land on the end.
                double want = pz.sweep * (1.0 - pz.u), dir = pz.sweep < 0.0 ? -1.0 : 1.0;
                double gap = remainder((a0 + want) - a1, 2.0 * M_PI);
                sw = want - gap;
                if(sw * dir < 0.0)
                    sw = 0.0;
                double left = pz.arc_left * (1.0 - pz.u);       // of the whole arc, stopped in once or more
                p->seg.len *= (mc_real)left;
                mcs.rest.seq = r->seq;
                mcs.rest.u = 1.0 - left;
            } else if(r->seq == mcs.rest.seq)
                mcs.rest.seq = 0;
            p->sweep = sw;
            p->seg.v_ceil = t->arc_tail.piece[0].v_ceil;
            p->seg.a_max = t->arc_tail.piece[0].a_max;
            p->seg.j_max = t->arc_tail.piece[0].j_max;
            p->seg.v_prog = r->arc.v_prog;
            mcs.prev_exit = r->arc.v_exit;
            mcs.read += 1 + r->n_cont;
        }
        {
            const char *axis = travel_over(p, mcs.prev_nm, end);
            if(!axis)
                axis = rot_travel_over(rot_end);
            if(axis) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu would leave the travel on %s ($130-$132): rebuild "
                         "the spool", (unsigned long)r->seq, axis);
                stop(mcs.why);
                return false;
            }
            if(keepout_piece(p, mcs.prev_nm, end))
                return keepout_stop(r->seq);
        }
        {
            const char *axis = piece_over(p, mcs.prev_nm, end, mcs.prev_rot, rot_end);
            if(axis) {
                snprintf(mcs.why, sizeof(mcs.why), "record %lu asks more of %s than its $ limits allow: rebuild the spool",
                         (unsigned long)r->seq, axis);
                stop(mcs.why);
                return false;
            }
        }
        // A probe stretch's motion is protected (probe_watch): its stop at a contact is acceleration-limited, no jerk
        // limit, as a probe move's latch is: its pieces carry the jerk whose ramp fits one 1 ms tick.
        protect_piece(p, r->seq);
        attach_outputs(p);
        memcpy(mcs.prev_nm, end, sizeof(mcs.prev_nm));
        memcpy(mcs.prev_rot, rot_end, sizeof(mcs.prev_rot));
        pz.seq = 0;                                         // the rest, if it was this one, is on its way
        if(sys.flags.single_block && !(r->flags & MCS_FLAG_GOES_ON))
            mcs.sb_hold = true;                             // single block: this line, then a stop at its end
        if(p->seg.len <= 0.0f)                              // a zero-length record: nothing to move
            continue;
        return true;
    }

    return false;
}

static void source_retired (uint32_t tag)
{
    mcs.retired = tag;
}

static const mc_source_t source = { source_next, source_retired };

// ---- pause, inspect, resume ---------------------------------------------------------------

static int64_t steps_to_nm (int32_t steps, uint_fast8_t idx)
{
    return (int64_t)llround((double)steps / settings.axis[idx].steps_per_mm * 1e6);
}

static void rot_from_machine (int64_t *rot)
{
    for(uint_fast8_t k = 0; k < MCS_ROTARY_AXES; k++)
        rot[k] = k < MCS_ROT ? steps_to_nm(sys.position[3 + k], 3 + k) : 0;
}

// A length for a G-code word in the parser's units now (the blocks are run as typed lines are).
static const char *units (double mm, int dec)
{
    return mc_fstr(gc_state.modal.units_imperial ? mm / 25.4 : mm, dec);
}

static bool spindle_on (void)
{
    spindle_t *sp = gc_spindle_get(-1);

    return sp && sp->state.on;
}

// Queue one block in grblHAL's own queue (run between lines, as typed ones are) and report, on later calls, when
// it has run: the queue is empty again and nothing moves. The step that calls it keeps calling until then.
static bool pz_block (const char *text)
{
    static char line[48];

    if(!pz.queued) {
        strncpy(line, text, sizeof(line) - 1);
        line[sizeof(line) - 1] = '\0';
        pz.queued = grbl.enqueue_gcode(line);
        return false;
    }
    // The block's last segments, queued after the stepper ran dry and flagged the cycle's end: grblHAL starts a cycle only
    // for a block in its planner, and that one is gone, so the pause waited for good (sim with stalls).
    if(state_get() == STATE_IDLE && !plan_get_current_block() && !st_is_stepping() &&
       (st_timed_pending() || mc_adapter_state() == MC_RUNNING)) {
        if((st_timed_pending() || mc_adapter_prime()) && !(sys.rt_exec_state & EXEC_CYCLE_START))
            system_set_exec_state_flag(EXEC_CYCLE_START);
        return false;
    }
    line[0] = '\0';                         // accepted only once the block before it has been taken: queues nothing
    if(state_get() != STATE_IDLE || plan_get_current_block() || st_timed_pending() || !grbl.enqueue_gcode(line))
        return false;
    pz.queued = false;

    return true;
}

static void pz_message (const char *text)
{
    report_message(text, Message_Plain);
}

// Where a lift goes, machine mm: $780 below machine zero, and at least $781 above the stop point (a job cutting
// above that height is still lifted clear of its cut), within the travel once Z is homed. A job that turns the part:
// the top of Z's travel (the table may be turned during the pause).
static double lift_height (int64_t stop_z_nm)
{
    double h = -(double)mcs_cfg.lift, above = (double)stop_z_nm * 1e-6 + (double)mcs_cfg.clearance;

    if(above > h)
        h = above;
    if((sys.homed.mask & bit(Z_AXIS)) && (mcs.axc.job || h > sys.work_envelope.max.values[Z_AXIS]))
        h = sys.work_envelope.max.values[Z_AXIS];

    return h;
}

// The small lift when the records stopped coming: $778 above the stop point, no higher than Z's travel once homed.
static double link_height (int64_t stop_z_nm)
{
    double z = (double)stop_z_nm * 1e-6, h = z + (double)mcp_link_lift();

    if((sys.homed.mask & bit(Z_AXIS)) && h > sys.work_envelope.max.values[Z_AXIS])
        h = sys.work_envelope.max.values[Z_AXIS];

    return h > z ? h : z;
}

// Over a point: X, Y and the rotary axes there, Z anywhere.
static bool over_point (const int64_t *nm, const int64_t *rot)
{
    for(uint_fast8_t idx = 0; idx < 3 + MCS_ROT; idx++) {
        if(idx == Z_AXIS)
            continue;
        int32_t want = nm_to_steps(idx < 3 ? nm[idx] : rot[idx - 3], idx);
        if(sys.position[idx] - want > 1 || want - sys.position[idx] > 1)
            return false;
    }

    return true;
}

static bool at_point (const int64_t *nm, const int64_t *rot)
{
    for(uint_fast8_t idx = 0; idx < 3 + MCS_ROT; idx++) {
        int32_t want = nm_to_steps(idx < 3 ? nm[idx] : rot[idx - 3], idx);
        if(sys.position[idx] - want > 1 || want - sys.position[idx] > 1)
            return false;
    }

    return true;
}

// The job stopped (a hold that completed, or at rest): note where, throw away what motioncore had queued, and set the
// reader back to the record the machine stopped in.
static void pause_stopped (sys_state_t state)
{
    uint32_t tag;
    double u, sweep;
    int in = mc_adapter_stopped_in(&tag, &u, &sweep);

    if(in < 0)
        return;                             // the planner side not settled yet: "not yet" is not "no piece" (the next pass)
    bool held = in > 0;
    uint32_t read = mcs.read;
    if(!held && mcs.spl.acc) {
        // At rest where a joined spline piece starts, that piece gathered but not handed over (its next record isn't here):
        // it is read again from there, as if the machine had stopped in it.
        in = 1;
        tag = mcs.spl.tag;
        u = mcs.spl.u0;
        sweep = 0.0;
    }
    pz.span_ok = in > 0 && mc_adapter_span_start(tag, pz.span_p0);   // before the reset throws the spans away
    {
        int64_t p0[N_AXIS];
        pz.axc_ok = in > 0 && mc_adapter_axc_start(tag, p0);         // S6
        for(uint_fast8_t idx = 0; idx < MCS_AXC_AXES; idx++)
            pz.axc_p0[idx] = pz.axc_ok && idx < N_AXIS ? p0[idx] : 0;
    }
    pz.arc_left = 1.0;
    if(in > 0 && tag && tag == mcs.rest.seq && !pz.axc_ok) {     // (an axis curve keeps its own: mcs.axc.rest_*)
                                                    // the second stop in this record: from its own start (mcs.rest)
        if(pz.span_ok) {
            memcpy(pz.span_p0, mcs.rest.p0, sizeof(pz.span_p0));
            u = mcs.rest.u + (1.0 - mcs.rest.u) * u;
        } else
            pz.arc_left = 1.0 - mcs.rest.u;         // (u and sweep stay the rest's own: the angle is counted from them)
    }
    st_reset();                             // motioncore starts afresh where the machine is (the adapter's reset)
    plan_reset();
    sync_position();
    if(state == STATE_HOLD)
        state_set(STATE_IDLE);              // the hold is over: grblHAL has the machine

    pz.seq = 0;
    if(in > 0) {
        pz.seq = tag;
        pz.u = u;
        pz.sweep = sweep;
        mcs.read = tag - 1;
    } else if(mcs.op.pending && !mcs.op.handed)
        mcs.read = mcs.op.seq - 1;          // stopped at an op not yet run: it runs after the resume
    if(pz.hand && pz.hand_seq) {
        // G88's stop: the motion before it is done and must not run again from wherever the operator left the machine
        // (it is the bore): the job goes on after the stop record
        pz.seq = 0;
        mcs.read = pz.hand_seq;
    }
    mcs.op.pending = mcs.op.handed = false;
    if(mcs.read != read)
        mcs.end_seen = false;               // set back: the end is read again (else, already read, it never would be)
    if(held)
        mcs.out_n = 0;                      // synchronised outputs not handed on: read again with their records; with no
                                            // piece held they stay, for the next one (their records are behind the reader)
    msg_rewind(held ? tag : 0);             // messages too
    spl_reset();
    store_seek(mcs.read);

    for(uint_fast8_t idx = 0; idx < 3; idx++)
        pz.stop_nm[idx] = steps_to_nm(sys.position[idx], idx);
    rot_from_machine(pz.stop_rot);
    pz.shift_at = mcs.shift_nm;
    spindle_t *sp = gc_spindle_get(-1);
    pz.sp_on = sp && sp->state.on;
    pz.sp_ccw = sp && sp->state.ccw;
    pz.rpm = sp ? sp->rpm : 0.0f;
    pz.coolant = gc_state.modal.coolant.value & 3u;
    memcpy(pz.tlo, mcs_run_tlo, sizeof(pz.tlo));    // the length the path so far was cut with (it may just have changed)
    pz.no_lift = !!(mcs.tool.flags & MCS_TOOL_NO_LIFT);
    if(pz.link)
        pz.skip_lift = !mcp_link_lift();
    // Not only where the pause would lift: after a stop that leaves the tool in place (an M0) the resume lifts it first.
    if(MCS_ROT && !mcs_cfg.tool_z && !pz.no_lift && !pz.hand)
        pz.no_lift = pz.dir_unknown = true;
    pz.state = Pause_Lifting;
    pz.sub = 0;
    pz.queued = false;
    if(contact_report)
        contact_reported();
}

// After a tool change: a tool length refused (why), or the operator's resume awaited (why NULL, $788 off): the job
// pauses there (the tool can be changed or measured again, a length typed).
// Paused at an op's point, at rest (a tool change's refused length, a probe's out of tolerance or refused length):
// the resume brings the machine back to where the motion stopped before the op, with the length it had there.
static void pause_at_op (bool tool, const char *message)
{
    memset(&pz, 0, sizeof(pz));
    pz.state = Pause_Paused;
    pz.at_tool_change = pz.tool = tool;
    memcpy(pz.stop_nm, mcs.prev_nm, sizeof(pz.stop_nm));  // the tool change's point on the path
    memcpy(pz.stop_rot, mcs.prev_rot, sizeof(pz.stop_rot));
    pz.shift_at = mcs.shift_nm;
    // the length the path up to here was cut with: at a tool change, or a length the job refused, the one before it (kept
    // with the op); at a probe's own pause the one in force (the op's is an earlier tool change's, or none)
    memcpy(pz.tlo, tool ? mcs.op.tlo : mcs_run_tlo, sizeof(pz.tlo));
    pz.sp_on = spindle_on();
    spindle_t *sp = gc_spindle_get(-1);
    pz.sp_ccw = sp && sp->state.ccw;
    pz.rpm = sp ? sp->rpm : 0.0f;
    pz.coolant = gc_state.modal.coolant.value & 3u;
    pz.no_lift = !!(mcs.tool.flags & MCS_TOOL_NO_LIFT);
    mcs.op.pending = mcs.op.handed = false;
    pz_message(message);
    if(fr_spool_event)
        fr_spool_event(0, mcs.op.seq);
}

static void pause_at_tool_change (const char *why)
{
    static char text[176];

    if(why)
        snprintf(text, sizeof(text), "spool paused at the tool change, record %lu: %s", (unsigned long)mcs.op.seq, why);
    else
        snprintf(text, sizeof(text), "spool waiting after the tool change, record %lu: $MCS=RESUME to go on",
                 (unsigned long)mcs.op.seq);
    pause_at_op(true, text);
}

#if MC_BENCH_WATCHDOG
// $MCS=TESTSURFACE's pretend surface, read from the stepper interrupt.
static struct { volatile bool on, above; volatile uint8_t axis; volatile int32_t at; } tsf;
static probe_get_state_ptr tsf_next;

static probe_state_t tsf_get_state (void)
{
    probe_state_t s = tsf_next();
    if(tsf.on) {
        int32_t at = sys.position[tsf.axis];
        s.triggered = tsf.above ? at >= tsf.at : at <= tsf.at;
    }
    return s;
}
#endif

// A number by hand: digits, a point, digits. Not strtof: newlib's float parsing allocates on the heap, which on the A7
// is full (the planner and the stack reserve take the rest): the bench's first pause build faulted in the Flight
// Recorder's float printf for that reason , and strtof would have done the same at the resume.
static float number (const char *s, const char **end)
{
    float v = 0.0f, scale = 1.0f;
    const char *p = s;

    while(*p >= '0' && *p <= '9')
        v = v * 10.0f + (float)(*p++ - '0');
    if(*p == '.') {
        p++;
        while(*p >= '0' && *p <= '9') {
            scale *= 0.1f;
            v += scale * (float)(*p++ - '0');
        }
    }
    *end = p;

    return v;
}

// "rpm:s,rpm:s,..." into the warm-up steps.
static void warm_parse (const char *text)
{
    pz.warm_n = 0;
    while(text && *text && pz.warm_n < MCS_WARM_STEPS) {
        const char *e;
        float rpm = number(text, &e);
        if(e == text || *e != ':')
            break;
        float sec = number(e + 1, &e);
        if(rpm > 0.0f && sec > 0.0f) {
            pz.warm_rpm[pz.warm_n] = rpm;
            pz.warm_s[pz.warm_n++] = sec;
        }
        while(*e == ',' || *e == ' ')
            e++;
        text = e;
    }
}

// A wait of sec seconds, started once; true when over.
static bool pz_wait (float sec)
{
    uint32_t now = hal.get_elapsed_ticks();

    if(!pz.waiting) {
        pz.waiting = true;
        pz.t = now + (uint32_t)(sec * 1000.0f);
    }
    if((int32_t)(now - pz.t) < 0)
        return false;
    pz.waiting = false;

    return true;
}

// G88's resume: the height (machine mm) of the next motion record's end, if it is above the machine; else where the
// machine is. Looks a few records ahead of the reader (the spindle record before it, say).
static double hand_next_z (void)
{
    double z = (double)sys.position[Z_AXIS] / settings.axis[Z_AXIS].steps_per_mm;
    mcs_record_t r;
    for(uint32_t i = mcs.read; i < mcs.stored && i < mcs.read + 8; i++) {
        if(!store_get(i, &r))
            break;
        if(r.kind == McsKind_Line || r.kind == McsKind_Arc) {
            double e = (double)((r.kind == McsKind_Line ? r.line.end[2] : r.arc.end[2]) + mcs.shift_nm) * 1e-6;
            return e > z ? e : z;
        }
    }
    return z;
}

static char pz_text[128];                   // the pause's messages (one buffer: each is sent before the next is made)

// A resume that can't go on: paused again where the machine is (Pause_Paused sees to the spindle); the next $MCS=RESUME
// starts from the beginning, with the tool length set then.
static void resume_back (const char *why)
{
    pz.state = Pause_Paused;
    pz.queued = pz.waiting = pz.hand_at = false;
    snprintf(pz_text, sizeof(pz_text), "spool resume: %s; still paused, $MCS=RESUME again", why);
    pz_message(pz_text);
}

// What the resume's steps were to set, looked at before the job goes on: a block of a step can fail (an alarm, a jog
// at that
// moment: error:9) and is then not run. NULL, or what is missing.
static const char *resume_lacks (void)
{
    spindle_t *sp = gc_spindle_get(-1);

    if(pz.sp_on && !(sp && sp->state.on && sp->state.ccw == pz.sp_ccw && fabsf(sp->rpm - pz.rpm) < 0.5f))
        return "the spindle is not running as the job had it";
    if(pz.coolant & ~gc_state.modal.coolant.value)
        return "the job's coolant is not on";
    return NULL;
}

static void pause_step (sys_state_t state)
{
    static char text[96];
    double z = (double)sys.position[Z_AXIS] / settings.axis[Z_AXIS].steps_per_mm;
    double lift = pz.link && pz.state == Pause_Lifting ? link_height(pz.stop_nm[Z_AXIS])
                                                       : lift_height(pz.state == Pause_Resuming ? pz.stop_z_new
                                                                                                : pz.stop_nm[Z_AXIS]);

    switch(pz.state) {

        case Pause_Stopping:
            // The hold has completed, or the job was at rest (waiting for records, at an op, or after an underrun:
            // pause_stopped waits while motioncore still moves). A cycle that starts after the pause began (its start
            // was already flagged) is held too.
            if(state == STATE_CYCLE)
                system_set_exec_state_flag(EXEC_FEED_HOLD);
            else if((state == STATE_HOLD && sys.holding_state == Hold_Complete) || state == STATE_IDLE) {
                if(!st_timed_pending())
                    pause_stopped(state);
                else if(!st_is_stepping() && !(sys.rt_exec_state & EXEC_CYCLE_START)) {
                    // The stepper ran dry during the stop itself, segments queued after it: they never run (the pause
                    // waited for good), and running them would move a machine that is held. What motioncore
                    // holds is past the machine, so where to go on from isn't known: the job ends, nothing moves.
                    snprintf(mcs.why, sizeof(mcs.why), "ran dry while pausing near record %lu of %lu: send it again to run it",
                             (unsigned long)mcs.read, (unsigned long)mcs.stored);
                    stop(mcs.why);
                }
            }
            break;

        case Pause_Lifting:
            // grblHAL's planner feeds motioncore again; straight up (not an undercutting tool), spindle and coolant off
            if(pz.sub == 0) {
                if(!mc_adapter_set_source(NULL))
                    break;
                mcs.src_held = false;
                pz.sub++;
            }
            if(pz.sub == 1) {
                snprintf(text, sizeof(text), "G53G0Z%s", units(lift, 4));
                if((pz.queued || (!pz.no_lift && !pz.skip_lift && z < lift - 0.001)) && !pz_block(text))
                    break;
                pz.sub++;
            }
            if(pz.sub == 2) {
                if((pz.queued || spindle_on()) && !pz_block("M5"))
                    break;
                pz.sub++;
            }
            if(pz.sub == 3) {
                if((pz.queued || (gc_state.modal.coolant.value & 3u)) && !pz_block("M9"))
                    break;
                pz.state = Pause_Paused;
                snprintf(text, sizeof(text), pz.dir_unknown
                          ? "spool paused at record %lu, not lifted: the tool's direction is not known ($779)"
                          : "spool paused at record %lu: jog and inspect; $MCS=TOOL, $MCS=RESUME",
                         (unsigned long)(pz.seq ? pz.seq : mcs.read));
                pz_message(text);
                if(fr_spool_event)
                    fr_spool_event(0, pz.seq ? pz.seq : mcs.read);
            }
            break;

        case Pause_Paused:
            // The spindle stays off until the resume.
            if(pz.queued || spindle_on()) {
                if(pz_block("M5") && !pz.locked_msg) {
                    pz.locked_msg = true;
                    pz_message("spool paused: the spindle stays off until $MCS=RESUME");
                }
            }
            break;

        case Pause_Resuming: {
            double sx = (double)pz.stop_nm[X_AXIS] * 1e-6, sy = (double)pz.stop_nm[Y_AXIS] * 1e-6;
            double sz = (double)pz.stop_z_new * 1e-6;
            if(state & (STATE_ALARM | STATE_ESTOP)) {
                resume_back("grblHAL is in alarm");
                break;
            }
            if(memcmp(mcs.cont_tlo, gc_state.modal.tool_length_offset, sizeof(mcs.cont_tlo))) {
                resume_back("the tool length changed meanwhile ($MCS=TOOL if the tool was)");
                break;
            }
            if(!store_up()) {
                resume_back("the SD card failed");
                break;
            }
            switch(pz.step) {

                case Resume_Warm:
                    if(pz.warm_i < pz.warm_n) {
                        if(!pz.waiting) {
                            snprintf(text, sizeof(text), "M%dS%s", pz.sp_ccw ? 4 : 3, mc_fstr(pz.warm_rpm[pz.warm_i], 0));
                            if(!pz_block(text))
                                break;
                        }
                        if(pz_wait(pz.warm_s[pz.warm_i]))
                            pz.warm_i++;
                        break;
                    }
                    pz.step++;
                    break;

                case Resume_Spindle:
                    if(pz.sp_on) {
                        if(!pz.waiting) {
                            snprintf(text, sizeof(text), "M%dS%s", pz.sp_ccw ? 4 : 3, mc_fstr(pz.rpm, 3));
                            if(!pz_block(text))
                                break;
                        }
                        if(!pz_wait(mcs_cfg.spinup))
                            break;
                    }
                    pz.step++;
                    break;

                case Resume_Flood:
                    if((pz.coolant & 1u) && !pz_block("M8"))
                        break;
                    pz.step++;
                    break;

                case Resume_Mist:
                    if((pz.coolant & 2u) && !pz_block("M7"))
                        break;
                    pz.step++;
                    break;

                case Resume_Up:
                    if(pz.hand) {
                        // G88: straight up at this X Y to the next move's height if the machine is lower (the retract
                        // record is then a level move); the operator may have retracted already, or moved X Y
                        double up = hand_next_z();
                        snprintf(text, sizeof(text), "G53G0Z%s", units(up, 4));
                        if((pz.queued || z < up - 0.001) && !pz_block(text))
                            break;              // (queued: the lift is collected once it has run)
                        pz.step++;
                        break;
                    }
                    // After the small lift, still over the stop point with the same tool length: straight back down
                    if(pz.link && !pz.queued && pz.stop_z_new == pz.stop_nm[Z_AXIS] && z > sz - 0.001 &&
                       over_point(pz.stop_nm, pz.stop_rot)) {
                        pz.step++;
                        break;
                    }
                    snprintf(text, sizeof(text), "G53G0Z%s", units(lift, 4));
                    if((pz.queued || (!pz.no_lift && z < lift - 0.001)) && !pz_block(text))
                        break;
                    pz.step++;
                    break;

                case Resume_Across: {
                    if(pz.hand && !pz.queued && !pz.hand_at) {
                        // G88: the job goes on from where the machine is now, once the lift is over: that is the stop
                        // point (nothing to come back to: across, down and the approach then have nothing to do)
                        if(state != STATE_IDLE || plan_get_current_block() || st_timed_pending())
                            break;
                        pz.hand_at = true;
                        for(uint_fast8_t idx = 0; idx < 3; idx++)
                            pz.stop_nm[idx] = steps_to_nm(sys.position[idx], idx);
                        pz.stop_z_new = pz.stop_nm[Z_AXIS];
                        sx = (double)pz.stop_nm[X_AXIS] * 1e-6;
                        sy = (double)pz.stop_nm[Y_AXIS] * 1e-6;
                    }
                    int32_t wx = nm_to_steps(pz.stop_nm[X_AXIS], X_AXIS), wy = nm_to_steps(pz.stop_nm[Y_AXIS], Y_AXIS);
                    bool away = labs((long)(sys.position[X_AXIS] - wx)) > 1 || labs((long)(sys.position[Y_AXIS] - wy)) > 1;
                    int n = snprintf(text, sizeof(text), "G53G0X%sY%s", units(sx, 4), units(sy, 4));
                    // S5: the rotary axes back to where they stopped, with X and Y while Z is up (degrees, not units)
                    for(uint_fast8_t k = 0; k < MCS_ROT && n > 0 && n < (int)sizeof(text); k++) {
                        int32_t w = nm_to_steps(pz.stop_rot[k], 3 + k);
                        if(labs((long)(sys.position[3 + k] - w)) > 1) {
                            away = true;
                            n += snprintf(text + n, sizeof(text) - n, "%c%s", "ABC"[k], mc_fstr((double)pz.stop_rot[k] * 1e-6, 4));
                        }
                    }
                    if((pz.queued || (!pz.no_lift && away)) && !pz_block(text))
                        break;
                    pz.step++;
                }   break;

                case Resume_Down:
                    snprintf(text, sizeof(text), "G53G0Z%s", units(sz + (double)mcs_cfg.clearance, 4));
                    if((pz.queued || (!pz.no_lift && z > sz + (double)mcs_cfg.clearance + 0.001)) && !pz_block(text))
                        break;
                    pz.step++;
                    break;

                case Resume_Feed:
                    snprintf(text, sizeof(text), "G53G1Z%sF%s", units(sz, 4), units(mcs_cfg.approach_feed, 1));
                    if((pz.queued || (!pz.no_lift && fabs(z - sz) > 0.0005)) && !pz_block(text))
                        break;
                    pz.step++;
                    break;

                case Resume_Arm: {
                    int64_t stop[3] = { pz.stop_nm[0], pz.stop_nm[1], pz.stop_z_new };
                    if(!at_point(stop, pz.stop_rot)) {
                        pz.state = Pause_Paused;
                        pz_message("spool resume: not at the stop point after the approach; still paused");
                        break;
                    }
                    const char *lacks = resume_lacks();
                    if(lacks) {
                        resume_back(lacks);
                        break;
                    }
                    if(!mc_adapter_set_source(&source))
                        break;
                    mcs.src_held = true;
                    for(uint_fast8_t idx = 0; idx < 3; idx++)
                        mcs.prev_nm[idx] = steps_to_nm(sys.position[idx], idx);
                    rot_from_machine(mcs.prev_rot);
                    mcs.prev_exit = 1e30f;
                    if(pz.shift_new != mcs.shift_nm && fr_spool_event)
                        fr_spool_event(3, mcs.read + 1);
                    mcs.shift_nm = pz.shift_new;
                    memcpy(mcs_run_tlo, gc_state.modal.tool_length_offset, sizeof(mcs_run_tlo));
                    if(pz.at_tool_change)
                        op_log("end");                      // a tool change the job waited after ends here
                    pz.state = Pause_None;
                    mcs.stop_by = Stop_None;
                    snprintf(text, sizeof(text), "spool resumed at record %lu%s", (unsigned long)(mcs.read + 1),
                             pz.skipped ? " (warm-up skipped)" : "");
                    pz_message(text);
                    if(fr_spool_event)
                        fr_spool_event(pz.skipped ? 2 : 1, mcs.read + 1);
                }   break;
            }
        }   break;

        default:
            break;
    }
}

// Start a pause: a feed hold if the job moves (motioncore's planned stop), then pause_stopped() at rest.
static void pause_begin (sys_state_t state)
{
    memset(&pz, 0, sizeof(pz));
    pz.state = Pause_Stopping;
    if(state == STATE_CYCLE)
        system_set_exec_state_flag(EXEC_FEED_HOLD);
}

// The records stopped coming: a job at rest that has run all it has, more expected, for $799 seconds. Not before the
// job's first motion or spindle start, nor while a single block waits for the operator.
// True when it pauses now.
static bool link_watch (sys_state_t state)
{
    static bool dry;
    static uint32_t since;
    uint32_t now = hal.get_elapsed_ticks(), wait = mcp_link_s();

    if(!(wait && mc_spool_starved() && !mcs.end_seen && !mcs.sb_hold && (mcs.retired || spindle_on()))) {
        dry = false;
        return false;
    }
    if(!dry) {
        dry = true;
        since = now;
    }
    if(now - since < wait * 1000u)
        return false;
    dry = false;
    pause_begin(state);
    pz.link = true;
    snprintf(pz_text, sizeof(pz_text), "spool pausing: no records for %lu s after record %lu; $MCS=RESUME goes on",
             (unsigned long)wait, (unsigned long)mcs.read);
    pz_message(pz_text);

    return true;
}

// $MCS=PAUSE, TOOL, CONT, RESUME, STOP: NULL when taken, else why not.
static const char *pause_command (const char *arg)
{
    static char why[96];
    sys_state_t state = state_get();

    if(!strcmp(arg, "PAUSE")) {
        if(mcs.phase != Mcs_Run)
            return "no job running";
        if(pz.state != Pause_None)
            return "already paused";
        if(mcs.op.handed)
            return "a tool change is running";
        if(!(state == STATE_CYCLE || state == STATE_IDLE || state == STATE_HOLD))
            return "not now (state)";
        pause_begin(state);
        mcs.stop_by = Stop_Operator;
        return NULL;
    }
    if(!strncmp(arg, "RESUME", 6) && mcs.phase == Mcs_Run && pz.state == Pause_None && mcs.sb_hold) {
        mcs.sb_hold = false;                // a single block stop: RESUME goes on as STEP does
        return NULL;
    }
    if(mcs.phase != Mcs_Run || pz.state != Pause_Paused)
        return "not paused";
    if(!strcmp(arg, "TOOL")) {
        pz.tool = true;
        pz_message("spool paused: doing a tool change; the new tool length is taken at $MCS=RESUME");
        return NULL;
    }
    if(!store_up() && (!strcmp(arg, "CONT") || !strncmp(arg, "RESUME", 6)))
        return "the SD card failed ($MCS says how): put it back, the board says when it can go on; or $MCS=STOP";
    if(!strcmp(arg, "CONT")) {
        if(mcs.stop_by == Stop_Contact)
            watch_after_probe = true;   // the rest starts where the probe touched: its first move armed once clear
        // The rest of the job comes as a new spool (seq from 1, its header flagged MCS_HDR_CONTINUES) from the stop
        // point below, then $MCS=RESUME runs the resume and goes on with it.
        static char line[160];
        int64_t z = pz.stop_nm[Z_AXIS] +
                    (int64_t)llround((double)(gc_state.modal.tool_length_offset[Z_AXIS] - pz.tlo[Z_AXIS]) * 1e6);
        mcs.stored = mcs.read = mcs.retired = 0;
        spl_reset();
        mcs.end_seen = mcs.end_stored = false;
        memset(&mcs.op, 0, sizeof(mcs.op));
        mcs.out_n = 0;
        msg_drop();
        pz.seq = mcs.axc.rest_seq = 0;
        pz.at_tool_change = false;
        store_clear();
        mcs.cont = true;
        plog_part++;                    // the probe log's part: this job's next spool
        memcpy(mcs.cont_tlo, gc_state.modal.tool_length_offset, sizeof(mcs.cont_tlo));
        snprintf(line, sizeof(line), "[MCS:CONT|from=%s,%s,%s|tlo=%s|rot=%s,%s,%s]" ASCII_EOL,
                 mc_fstr((double)pz.stop_nm[0] * 1e-6, 4), mc_fstr((double)pz.stop_nm[1] * 1e-6, 4), mc_fstr((double)z * 1e-6, 4),
                 mc_fstr((double)gc_state.modal.tool_length_offset[Z_AXIS], 4), mc_fstr((double)pz.stop_rot[0] * 1e-6, 4),
                 mc_fstr((double)pz.stop_rot[1] * 1e-6, 4), mc_fstr((double)pz.stop_rot[2] * 1e-6, 4));
        hal.stream.write(line);
        return NULL;
    }
    if(!strcmp(arg, "STOP")) {
        snprintf(mcs.why, sizeof(mcs.why), "ended during a pause at record %lu: resend from there",
                 (unsigned long)(pz.seq ? pz.seq : mcs.read + 1));
        stop(mcs.why);
        return NULL;
    }
    if(strncmp(arg, "RESUME", 6))
        return "unknown";
    if(state != STATE_IDLE)
        return "not idle";
    if(mcs.stop_by == Stop_Contact && !mcs.cont && hal.probe.get_state().triggered)
        return "the probe still touches: jog it clear (or BearCAM sends the rest, $MCS=CONT)";

    if(mcs.stale && !mcs.cont)
        return "the work offset changed: the rest of this spool is stale; BearCAM sends the rest ($MCS=CONT), or $MCS=STOP";

    int64_t shift = mcs.shift_nm;
    if(mcs.cont) {
        // The rest of the job, as BearCAM recomputed it: its header, then it runs from its first record.
        mcs_record_t h;
        bool reset;
        if(!record_get(0, &h, &reset))
            return reset ? "reset" : "the rest of the job has not arrived (no header record)";
        if(h.kind != McsKind_Header || !record_ok(&h))
            return "the rest of the job: bad header record";
        {
            const char *w = axc_header(&h, &mcs.axc.job);
            if(w)
                return w;
        }
        if(!(h.header.flags & MCS_HDR_CONTINUES))
            return "the spool sent is not the rest of this job (its header lacks MCS_HDR_CONTINUES)";
        if(h.header.stamp != limits_stamp())
            return "the rest of the job was built for other limits: rebuild it";
        if(memcmp(mcs.cont_tlo, gc_state.modal.tool_length_offset, sizeof(mcs.cont_tlo)))
            return "the tool length changed after $MCS=CONT: $MCS=CONT again and send the rest again";
        mcs.stamp_spool = h.header.stamp;
        mcs.tool_info = !!(h.header.tool.flags & MCS_TOOL_INFO);
        mcs.tool = h.header.tool;
        shift = 0;
        if(mcs.tool_info) {
            const char *w = tool_shift(&mcs.tool, &shift);
            if(w)
                return w;
        }
    } else {
        // The tool: a length that changed is taken only after "doing tool change", and only as the spool allows.
        if(pz.at_tool_change && mcs.op.kind == McsKind_ToolChange) {
            const char *w = tool_change_why(true);
            if(w)
                return w;
        }
        bool changed = !!memcmp(pz.tlo, gc_state.modal.tool_length_offset, sizeof(pz.tlo));
        if(changed && !pz.tool)
            return "the tool length changed during the pause: $MCS=TOOL if the tool was changed";
        if(mcs.tool_info && (pz.at_tool_change || changed)) {      // a new tool's stretch, or a new length
            const char *w = tool_shift(&mcs.tool, &shift);
            if(w)
                return w;
        } else if(changed)
            return "this spool has no tool block: it can't take a new tool length";
    }
    pz.shift_new = shift;
    pz.stop_z_new = pz.stop_nm[Z_AXIS] +
                     (int64_t)llround((double)(gc_state.modal.tool_length_offset[Z_AXIS] - pz.tlo[Z_AXIS]) * 1e6);
    if(pz.dir_unknown && mcs_cfg.tool_z)
        pz.no_lift = pz.dir_unknown = false;        // $779 set during the pause
    if(pz.no_lift) {
        int64_t stop[3] = { pz.stop_nm[0], pz.stop_nm[1], pz.stop_z_new };
        if(!at_point(stop, pz.stop_rot)) {
            snprintf(why, sizeof(why), "%s: jog back to machine X%s Y%s Z%s first",
                     pz.dir_unknown ? "the tool's direction is not known ($779)" : "an undercutting tool",
                     mc_fstr((double)stop[0] * 1e-6, 3), mc_fstr((double)stop[1] * 1e-6, 3), mc_fstr((double)stop[2] * 1e-6, 3));
            return why;
        }
    }

    // The warm-up: the long one after $784 minutes off (or a spindle that hasn't run since
    // boot), the short one after $786; always the whole of it, whatever the job's speed; SKIP skips it.
    pz.warm_n = pz.warm_i = 0;
    pz.skipped = false;
    if(pz.sp_on) {
        uint32_t off_min = mcs_spindle_seen ? (hal.get_elapsed_ticks() - mcs_spindle_last_on) / 60000u : UINT32_MAX;
        const char *steps = off_min >= (uint32_t)mcs_cfg.warm_long_min ? mcs_cfg.warm_long :
                             off_min >= (uint32_t)mcs_cfg.warm_short_min ? mcs_cfg.warm_short : NULL;
        if(steps && *steps) {
            if(strstr(arg + 6, "SKIP"))
                pz.skipped = true;
            else
                warm_parse(steps);
        }
    }
    if(mcs.cont) {
        // the rest of the job is taken: it was computed against the offsets set now, its tool length and Z shift included
        // (so a RESUME after this one was given up finds them as the pause's own)
        mcs.cont = mcs.stale = false;
        if(shift != mcs.shift_nm && fr_spool_event)
            fr_spool_event(3, 1);
        mcs.shift_nm = pz.shift_at = shift;
        pz.stop_nm[Z_AXIS] = pz.stop_z_new;
        memcpy(pz.tlo, gc_state.modal.tool_length_offset, sizeof(pz.tlo));
        mcs.read = mcs.retired = 0;
        spl_reset();
        offsets_take(&mcs_run_off);
        mcs_off_told = mcs_run_off;
    }
    memcpy(mcs.cont_tlo, gc_state.modal.tool_length_offset, sizeof(mcs.cont_tlo));
    pz.state = Pause_Resuming;
    pz.step = Resume_Warm;
    pz.queued = pz.waiting = false;

    return NULL;
}

// ---- settings ($780-$788) ---------------------------------------------------------------------------------

static const setting_detail_t mcs_settings[] = {
    { MCS_SETTING_LIFT, Group_General, "Spool pause: lift below machine zero", "mm", Format_Decimal, "##0.0", "0", "500", Setting_NonCore, &mcs_cfg.lift },
    { MCS_SETTING_CLEARANCE, Group_General, "Spool resume: rapid to above the stop point", "mm", Format_Decimal, "#0.00", "0", "50", Setting_NonCore, &mcs_cfg.clearance },
    { MCS_SETTING_FEED, Group_General, "Spool resume: approach feed", "mm/min", Format_Decimal, "###0.0", "1", "5000", Setting_NonCore, &mcs_cfg.approach_feed },
    { MCS_SETTING_SPINUP, Group_General, "Spool resume: wait after spindle on", "s", Format_Decimal, "#0.0", "0", "60", Setting_NonCore, &mcs_cfg.spinup },
    { MCS_SETTING_WARM_LONG_MIN, Group_General, "Spool resume: long warm-up after off", "min", Format_Decimal, "###0", "0", "100000", Setting_NonCore, &mcs_cfg.warm_long_min },
    { MCS_SETTING_WARM_LONG, Group_General, "Spool resume: long warm-up rpm:s,...", NULL, Format_String, "x(47)", "0", "47", Setting_NonCore, mcs_cfg.warm_long },
    { MCS_SETTING_WARM_SHORT_MIN, Group_General, "Spool resume: short warm-up after off", "min", Format_Decimal, "###0", "0", "100000", Setting_NonCore, &mcs_cfg.warm_short_min },
    { MCS_SETTING_WARM_SHORT, Group_General, "Spool resume: short warm-up rpm:s,...", NULL, Format_String, "x(47)", "0", "47", Setting_NonCore, mcs_cfg.warm_short },
    { MCS_SETTING_TC_AUTO, Group_General, "Spool: tool changes automatic, no resume", NULL, Format_Bool, NULL, NULL, NULL, Setting_NonCore, &mcs_cfg.tc_auto },
    { MCS_SETTING_FILE_MB, Group_General, "Spool: file on the SD card", "MB, 0: as it is", Format_Int16, "###0", "0", "4095", Setting_NonCore, &mcs_cfg.file_mb },
#if N_AXIS > 3
    { MCS_SETTING_TOOL_Z, Group_General, "Spool: the tool always points along Z (no tilting head)", NULL, Format_Bool, NULL, NULL, NULL, Setting_NonCore, &mcs_cfg.tool_z },
#endif
};

// The spool file's size, MB ($789).
// 0, the default: the file on the card is kept, whatever its size, and a new one is 256 MB. So a board that loses its
// settings keeps its file and the job in it (a default of 256 dropped a good 128 MB file).
uint16_t mc_spool_file_mb (void)
{
    return mcs_cfg.file_mb && mcs_cfg.file_mb < 16 ? 16 : mcs_cfg.file_mb;
}

static void mcs_settings_save (void)
{
    hal.nvs.memcpy_to_nvs(mcs_nvs, (uint8_t *)&mcs_cfg, sizeof(mcs_cfg), true);
}

// Defaults: the long warm-up (5 minutes each at 6, 12, 18 and 24 thousand rpm) after 12 hours off, a short one after
// an hour.
static void mcs_settings_defaults (void)
{
    memset(&mcs_cfg, 0, sizeof(mcs_cfg));
    mcs_cfg.lift = 10.0f;
    mcs_cfg.clearance = 2.0f;
    mcs_cfg.approach_feed = 300.0f;
    mcs_cfg.spinup = 3.0f;
    mcs_cfg.warm_long_min = 720.0f;
    strcpy(mcs_cfg.warm_long, "6000:300,12000:300,18000:300,24000:300");
    mcs_cfg.warm_short_min = 60.0f;
    strcpy(mcs_cfg.warm_short, "12000:60");
    mcs_cfg.file_mb = 0;
}

static void mcs_settings_restore (void)
{
    mcs_settings_defaults();
    mcs_settings_save();
}

static void mcs_settings_load (void)
{
    if(hal.nvs.memcpy_from_nvs((uint8_t *)&mcs_cfg, mcs_nvs, sizeof(mcs_cfg), true) != NVS_TransferResult_OK)
        mcs_settings_restore();
    mcs_cfg.warm_long[MCS_WARM_TEXT - 1] = mcs_cfg.warm_short[MCS_WARM_TEXT - 1] = '\0';
}

static setting_details_t mcs_setting_details = {
    .settings = mcs_settings,
    .n_settings = sizeof(mcs_settings) / sizeof(setting_detail_t),
    .save = mcs_settings_save,
    .load = mcs_settings_load,
    .restore = mcs_settings_restore
};

// ---- running a job ------------------------------------------------------------------------------

// The header, record 1 (i 0), or its continuation: it may still be queued, or on the card or chip and not yet read
// back (up to 3 s). False with
// *reset set if a reset came meanwhile.
static bool record_get (uint32_t i, mcs_record_t *h, bool *reset)
{
    bool have = mcs.stored > i && store_get(i, h);

    *reset = false;
#if MCS_STORE_SD
    for(uint32_t t0 = hal.get_elapsed_ticks(); !have && mcs.stored > i && hal.get_elapsed_ticks() - t0 < 3000;
        have = store_get(i, h)) {
        if(!fl_wait_step()) {           // runs the realtime handler, which services the store
            *reset = true;
            return false;
        }
    }
#endif
    return have;
}

static const char *run (void)
{
    mcs_record_t h;
    bool reset, have = record_get(0, &h, &reset);
    if(reset)
        return "reset";
    if(!have || h.kind != McsKind_Header || !record_ok(&h))
        return "no header record";
    {
        const char *w = axc_header(&h, &mcs.axc.job);
        if(w)
            return w;
    }
    if(h.header.flags & MCS_HDR_CONTINUES)
        return "this spool is the rest of a paused job: $MCS=CONT, then $MCS=RESUME";
    mcs.stamp_spool = h.header.stamp;
    mcs.stamp_here = limits_stamp();
    if(mcs.stamp_spool != mcs.stamp_here)
        return "limits stamp: the spool was built for other limits, rebuild it";
    if(state_get() != STATE_IDLE)
        return "not idle";
    // The first tool's stretch: with a tool block, the tool length set now must be one it accepts (as a Z shift).
    memcpy(mcs_run_tlo, gc_state.modal.tool_length_offset, sizeof(mcs_run_tlo));
    mcs.tool_info = !!(h.header.tool.flags & MCS_TOOL_INFO);
    mcs.tool = h.header.tool;
    mcs.shift_nm = 0;
    if(mcs.tool_info) {
        static char why[72];
        const char *w = tool_shift(&mcs.tool, &mcs.shift_nm);
        if(w) {
            snprintf(why, sizeof(why), "%s", w);
            return why;
        }
    }
    memset(&pz, 0, sizeof(pz));
    offsets_take(&mcs_run_off);
    mcs_off_told = mcs_run_off;
    mcs.stale = mcs.cont = false;
    mcs.sb_hold = false;
    mcs.stop_by = Stop_None;
    // The job starts where the machine is: its first motion record starts at the current position.
    for(uint_fast8_t idx = 0; idx < 3; idx++)
        mcs.prev_nm[idx] = (int64_t)llround((double)sys.position[idx] / settings.axis[idx].steps_per_mm * 1e6);
    rot_from_machine(mcs.prev_rot);
    mcs.n_rotary = 0;
    mcs.prev_exit = 1e30f;
    mcs.read = mcs.retired = 0;
    spl_reset();
    mcs.spl.n_spans = mcs.spl.n_pieces = 0;
    mcs.axc.n = mcs.axc.rest_seq = 0;
    mcs.end_seen = false;
    mcs.error = NULL;
    if(!mc_adapter_set_source(&source))
        return "motion in progress";
    mcs.src_held = true;
    mcs.phase = Mcs_Run;
    mcs.out_n = 0;
    msg_drop();
    plog_job++;                             // the probe log's job (RUNs since boot), its first part
    plog_part = 0;
#if MCS_STORE_SD
    mc_spool_sd_gauge_reset();
#endif
    bool go = mc_adapter_prime();
    if(mcs.phase == Mcs_Error) {
        // A record refused as it was primed (the travel check, a bad record, the $ limits): nothing moves; what was
        // primed is thrown away here, at rest, and RUN answers with why.
        st_reset();
        plan_reset();
        sync_position();
        mcs.halting = false;
        return mcs.error ? mcs.error : "refused";
    }
    if(go)
        system_set_exec_state_flag(EXEC_CYCLE_START);

    return NULL;
}

// A reset (a sender's stop, 0x18; an E-stop; an alarm) ends a running job. Found on the A7 bench: without this the
// spool stayed in RUN, and the restart below sent a cycle start as soon as grblHAL was idle again: clearing the
// alarm ($X) set the rest of the job moving, from a machine that had stopped somewhere else. grblHAL calls this
// from interrupt context: it only leaves a flag for the foreground.
static void mcs_on_reset (void)
{
    mcs_reset_seen = true;
    if(mcs_next_reset)
        mcs_next_reset();
}

// grblHAL's stop (0x19: a sender, a pendant's key) is no reset and does not call grbl.on_reset; it calls
// hal.driver_reset, as
// a reset does too, in the foreground. The job ends the same way (it stayed in RUN, and an op already read ran
// where the machine had stopped). At start-up, and with no job, the flag does nothing.
static void mcs_on_driver_reset (void)
{
    mcs_reset_seen = true;
    // A pause's block waiting in grblHAL's queue would still run after a stop (a reset empties the queue itself).
    if(mcs.phase == Mcs_Run && pz.queued && !sys.reset_pending && hal.stream.cancel_read_buffer)
        hal.stream.cancel_read_buffer();
    mcs_next_driver_reset();
    macro_status_release();                 // a macro it ended: nothing left to answer
}

static void mcs_step (uint_fast16_t state);

// The position guard: a spool job moves the machine without grblHAL's parser and planner, which must learn where it is when
// they have it again. With grblHAL holding the machine, idle and nothing queued, both must agree with the
// machine position: the planner to the step, the parser within a step (its target need not fall on one). A mismatch
// is put right on the spot (both re-synced to the machine position, the truth: the steps sent), counted and logged
// ([MCPOS] in $MCS, a message once per mismatch), so the cause can be found and fixed; it never stops the machine or
// asks anything of the user.
static struct {
    uint32_t checks, plan_bad, gc_bad, fixed;
    float worst_mm;             // the largest disagreement seen, mm
    bool told;
} pg;

static void position_guard (uint_fast16_t state)
{
    if(state != STATE_IDLE || mcs.src_held || mcs.resync || plan_get_current_block() || st_timed_pending() ||
       sys.probing_state != Probing_Off)
        return;                             // (inside grblHAL's probe cycle the parser learns the position at its end)
    pg.checks++;
    float *pl = plan_get_position();
    bool bad = false;
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
        float step = 1.0f / settings.axis[idx].steps_per_mm, m = (float)sys.position[idx] * step;
        float dp = fabsf(pl[idx] - m), dg = fabsf(gc_state.position[idx] - m);
        if(dp > 0.5f * step) {
            pg.plan_bad++;
            bad = true;
        }
        if(dg > 1.01f * step) {
            pg.gc_bad++;
            bad = true;
        }
        if(dp > pg.worst_mm)
            pg.worst_mm = dp;
        if(dg > pg.worst_mm)
            pg.worst_mm = dg;
    }
    if(bad) {
        sync_position();
        pg.fixed++;
        if(!pg.told) {
            pg.told = true;
            pz_message("position guard: grblHAL's planner or parser disagreed with the machine position; re-synced "
                       "($MCS [MCPOS])");
        }
    } else
        pg.told = false;
}

// The job is over (done, or ended at rest): motioncore goes back to grblHAL's planner, and the parser and the planner
// learn where the machine is. Without it they kept the position the spool started from, and the next G-code move
// went from there: a G0 X0 Y0 after a job moved nothing (found by Sender's run on the A7).
static bool give_back (void)
{
    if(!mc_adapter_set_source(NULL))
        return false;
    mcs.src_held = false;
    sync_position();
    return true;
}

#if MCS_STORE_SD
static on_execute_realtime_ptr mcs_next_execute_delay;

static void mcs_execute_delay (uint_fast16_t state)
{
    mc_spool_sd_wd_pass();
    if(mcs_next_execute_delay)
        mcs_next_execute_delay(state);
}
#endif

static void mcs_execute_realtime (uint_fast16_t state)
{
#if MCS_STORE_SD
    mc_spool_sd_stamp(0);
    mc_spool_sd_wd_pass();
#endif
    mcs_next_execute_realtime(state);
#if MCS_STORE_SD
    mc_spool_sd_stamp(1);
    mc_spool_sd_gauge(mcs.phase == Mcs_Run);
    mc_spool_sd_probe_gauge(sys.probing_state == Probing_Active);
#endif
    mcs_step(state);
#if MCS_STORE_SD
    mc_spool_sd_stamp(2);
#endif
}

// [MCS:CHANGED|record=N|mpos=x,y,z|wco=x,y,z|g5x=n|tlo=z|stale=0/1]: machine position, grblHAL's work coordinate
// offset (G5x + G92 + tool length, as its status reports give WCO), the active system (0 = G54), the tool length.
static void offsets_tell (const mcs_offsets_t *o)
{
    static char line[200];
    double mpos[3], wco[3];

    for(uint_fast8_t idx = 0; idx < 3; idx++) {
        mpos[idx] = (double)sys.position[idx] / settings.axis[idx].steps_per_mm;
        wco[idx] = (double)o->cs_xyz[idx] + (double)o->g92[idx] + (double)o->tlo[idx];
    }
    mcs.n_changed++;
    // seven numbers: within mc_fstr's ring of eight
    snprintf(line, sizeof(line), "[MCS:CHANGED|record=%lu|mpos=%s,%s,%s|wco=%s,%s,%s|g5x=%lu|tlo=%s|stale=%d]" ASCII_EOL,
             (unsigned long)(pz.state != Pause_None && pz.seq ? pz.seq : mcs.read + 1),
             mc_fstr(mpos[0], 3), mc_fstr(mpos[1], 3), mc_fstr(mpos[2], 3), mc_fstr(wco[0], 3), mc_fstr(wco[1], 3),
             mc_fstr(wco[2], 3), (unsigned long)o->cs, mc_fstr((double)o->tlo[Z_AXIS], 3),
             (int)(mcs.stale || offsets_work_differ(o, &mcs_run_off)));
    hal.stream.write_all(line);
}

static void mcs_step (uint_fast16_t state)
{

    if(mcs_reset_seen) {
        mcs_reset_seen = false;
        if(mcs.phase == Mcs_Run) {
            snprintf(mcs.why, sizeof(mcs.why), "stopped by a reset at record %lu of %lu: send it again to run it",
                     (unsigned long)mcs.read, (unsigned long)mcs.stored);
            stop(mcs.why);
            mcs_in_op = false;
            // grblHAL stops the machine and throws the queues away itself: no hold of ours (after its stop, back in IDLE, a
            // hold asked for here would leave it in HOLD)
            mcs.halting = false;
            system_clear_exec_state_flag(EXEC_FEED_HOLD);
        }
    }

    if(edge.next && !edge.wanted)
        edge_release();                         // the tool change didn't come to it (a pause, a stop)
    edge.wanted = false;

    // grblHAL runs no G-code after a refused line until one is taken: a refused $MCS=RESUME often says what to type first
    if(mcs_refused) {
        mcs_refused = false;
        if(pz.state == Pause_Paused && !hal.stream.file)
            gc_state.last_error = Status_OK;
    }

    static bool table_hooked;
    if(!table_hooked) {                         // after every plugin has started
        table_hooked = true;
        if((table_next_set = grbl.tool_table.set_tool))
            grbl.tool_table.set_tool = table_set;
    }

    // A tool change's macro: how it ends. grblHAL calls here before it runs each line, so an error that ended it is still
    // there at the first call after it.
    if(mcs.op.handed && mcs.op.kind == McsKind_ToolChange && (state != STATE_IDLE || hal.stream.file || GC_TOOL_CHANGE))
        mcs.op.acted = true;
    if(mcs.op.handed && mcs.op.kind == McsKind_ToolChange && !mcs.op.macro_end) {
        if(hal.stream.file)
            mcs.op.macro = true;
        else if(mcs.op.macro)
            mcs.op.macro_end = true;
        if(mcs.op.macro && gc_state.last_error != Status_OK && gc_state.last_error != Status_Handled &&
           gc_state.last_error != Status_Unhandled)
            mcs.op.failed = (uint8_t)gc_state.last_error;
    }

    store_service();

    // A job that ended while the machine moved (stop()): once the hold has completed, or the machine came to rest on
    // its own, motioncore's queue and the stepper's are thrown away and grblHAL has the machine where it stopped. A
    // line waiting for the machine to stop (a G43.1 waits in grblHAL's buffer sync) then runs.
    if(mcs.halting) {
        uint32_t tag;
        double u, sweep;
        if(state == STATE_CYCLE)
            system_set_exec_state_flag(EXEC_FEED_HOLD);     // it started moving after the job ended: hold it
        // (STATE_IDLE is 0, no bit to test for: tested as one, a job that ended from Idle with motion left, a pause
        // that ran
        // dry in its own stop say, kept its path, and the next jog ran it. Found in testing.)
        if(!(state == STATE_IDLE || (state & (STATE_CYCLE | STATE_HOLD))))
            mcs.halting = false;                // a reset or an alarm: grblHAL threw it all away already
        // (after an underrun: motioncore still moving, where mc_adapter_stopped_in says when that is at rest,
        // or segments queued that the stopped stepper never runs)
        else if(((state == STATE_HOLD && sys.holding_state == Hold_Complete) || state == STATE_IDLE) &&
                !st_is_stepping() && (st_timed_pending() || mc_adapter_stopped_in(&tag, &u, &sweep) >= 0)) {
            st_reset();
            plan_reset();
            sync_position();
            if(state == STATE_HOLD)
                state_set(STATE_IDLE);
            mcs.halting = false;
        }
    }

    // An alarm without a reset (a spindle that doesn't reach its speed, say) ends the job too: left in RUN, $X would set
    // the rest of it moving through the restarts below (a reset does it above). Once the
    // stepper has run out, what motioncore still has is thrown away. A pause or a tool change has the machine itself.
    if(mcs.phase == Mcs_Run && pz.state == Pause_None && !mcs.op.handed && !mcs_in_op &&
       (state & (STATE_ALARM | STATE_ESTOP)) && !st_is_stepping()) {
        snprintf(mcs.why, sizeof(mcs.why), "stopped by an alarm at record %lu of %lu: send it again to run it",
                 (unsigned long)mcs.read, (unsigned long)mcs.stored);
        stop(mcs.why);
        st_reset();
        plan_reset();
        sync_position();
        mcs.halting = false;
    }

    if(spindle_on()) {                      // a warm-up is due after the spindle has been off a while
        mcs_spindle_seen = true;
        mcs_spindle_last_on = hal.get_elapsed_ticks();
    }

#if MCS_STORE_SD
    // The SD card failed (mc_spool_sd.c: several operations in a row): the job pauses (lift, spindle and coolant
    // off), unless
    // all of it has been read, and can be resumed once the same card is back. A tool change or a probe
    // running then ends first.
    {
        static bool down;
        if(mcs.phase != Mcs_Run)
            down = false;
        else if(store_up()) {
            bool back = down && pz.state != Pause_None;
            down = false;                   // first: a message that waits for USB runs this step again from inside its wait
            if(back)
                pz_message("spool: the SD card is back with the job's records: $MCS=RESUME goes on");
        } else {
            down = true;
            if(!mcs.end_seen && pz.state == Pause_None && !mcs.op.handed && !mcs_in_op) {
                pause_begin(state);
                snprintf(pz_text, sizeof(pz_text), "spool pausing: the SD card failed at record %lu of %lu: put it back",
                         (unsigned long)mcs.read, (unsigned long)mcs.stored);
                pz_message(pz_text);
                return;
            }
        }
    }
#endif

    // The offsets the spool was computed against: any change is told to the sender; a work offset
    // changed makes the rest of the spool stale: the job pauses (after a tool change that runs, if one does) and the
    // rest comes from BearCAM ($MCS=CONT). A pause, a tool change, a macro: whoever changed it.
    if(mcs.phase == Mcs_Run && !gcode_running) {
        mcs_offsets_t now;
        offsets_take(&now);
        if(memcmp(&now, &mcs_off_told, sizeof(now))) {
            mcs_off_told = now;
            offsets_tell(&now);
        }
        if(!mcs.stale && !mcs.cont && offsets_work_differ(&now, &mcs_run_off)) {
            mcs.stale = true;
            snprintf(pz_text, sizeof(pz_text), "spool: the work offset changed at record %lu; the rest of the spool is stale, "
                     "BearCAM sends the rest ($MCS=CONT)", (unsigned long)(pz.seq ? pz.seq : mcs.read + 1));
            pz_message(pz_text);
        }
        if(mcs.stale && pz.state == Pause_None && !mcs.op.handed && !mcs_in_op) {
            pause_begin(state);
            return;
        }
    }

    if(mcs.phase == Mcs_Run && link_watch(state))
        return;

    probe_watch(state);
    if(mcs.phase == Mcs_Run)
        msg_poll(false);                    // messages whose moves have started

    // A pause has the machine: grblHAL's planner feeds motioncore, jogs and typed moves are the operator's.
    if(mcs.phase == Mcs_Run && pz.state != Pause_None) {
        pause_step(state);
        return;
    }

    // The spool's positions are machine coordinates the PC computed with the tool length it knew. A line that
    // changes the offset while the job runs (G43.1 or G49 from the sender: grblHAL's planner is empty during a
    // spool, so it runs at once) is not in them: hold the machine and end the job. Found on the A7 bench: a G43.1
    // typed at a tool change runs after op_poll's look, so the job went on with the new length
    // unapplied. op_poll still looks at the hand-over; this catches the rest, at any point of the job.
    // With tool blocks the job pauses instead: the new length is the operator's to confirm at the resume,
    // which takes it as a Z shift if the job accepts it. Found on the A7 bench: a G43.1 typed during a
    // manual tool change runs only after the tool change completes, after the spool has already looked.
    if(mcs.phase == Mcs_Run && !mcs.op.handed && !gcode_running &&
       memcmp(mcs_run_tlo, gc_state.modal.tool_length_offset, sizeof(mcs_run_tlo))) {
        if(mcs.tool_info) {
            pause_begin(state);
            pz.tool = true;
            snprintf(pz_text, sizeof(pz_text), "spool pausing: the tool length changed at record %lu; $MCS=RESUME takes it",
                     (unsigned long)mcs.read);
            pz_message(pz_text);
            return;
        }
        system_set_exec_state_flag(EXEC_FEED_HOLD);
        snprintf(mcs.why, sizeof(mcs.why), "the tool length changed at record %lu: the spool does not include it",   // under 80 (mcs.why)
                 (unsigned long)mcs.read);
        stop(mcs.why);
    }

    // The cycle ended before a waiting op's point with the
    // job's motion left: motioncore still moving (the stepper ran dry, an underrun) or segments queued after the stepper
    // flagged the cycle's end. The op below waits for rest and the restart further down skips a job with an op waiting,
    // so nothing started the cycle again: the machine stood mid-path, the spindle on, for good. It goes on to the op's
    // point. Only from IDLE and only in a job that runs: a pause returned above, a stop, reset or alarm ended the job; a
    // hold, the door and a tool change are states of their own. A hold in the same instant: grblHAL starts and holds.
    if(mcs.phase == Mcs_Run && mcs.op.pending && !mcs.op.handed && !mcs_in_op && state == STATE_IDLE &&
       (st_timed_pending() || mc_adapter_state() == MC_RUNNING || mc_adapter_state() == MC_PAUSING)) {
        if(st_timed_pending() || mc_adapter_prime())
            system_set_exec_state_flag(EXEC_CYCLE_START);
    }

    if(mcs.phase == Mcs_Run && mcs.op.pending && !mcs_in_op) {
        // A non-motion record: at rest, the motion before it finished, it runs (a tool change is handed over
        // and polled until grblHAL has finished it).
        mc_state ms = mc_adapter_state();
        if(mcs.op.handed)
            op_poll(state_get());
        else if(state == STATE_IDLE && !st_timed_pending() && (ms == MC_DONE || ms == MC_IDLE) &&
                (mcs.op.kind != McsKind_ToolChange || edge_wait()))
            op_run();
    }
    // An op that paused the job (a refused tool length, a probe out of tolerance) leaves the machine where the op did:
    // the pause has it now, not the checks below (a probe's stop point is not where the last piece ended).
    if(pz.state != Pause_None)
        return;

    // During a spool job grblHAL's own planner stays empty (the spool is motioncore's source); a block there is a
    // move from outside the job: a jog, an MDI move, the Flight Recorder's retract. It runs when the machine next
    // moves, merged with the job's restart, and displaces the rest of the job (the A7 bench: a 5 mm
    // jog while the job waited for records, the rest of the job 5 mm off). So it ends the job; the move itself
    // goes on as grblHAL's. A tool change handed to grblHAL (op.pending) uses the planner by design.
    if(mcs.phase == Mcs_Run && !mcs.op.pending && plan_get_current_block() != NULL) {
        snprintf(mcs.why, sizeof(mcs.why), "a move from outside the job (jog, MDI, retract), record %lu: resend", (unsigned long)mcs.read);   // under 80 (mcs.why) with 6-digit records
        stop(mcs.why);
    }

    // And as a second guard, the machine must stay where the last piece ended while nothing of the job moves.
    if(mcs.phase == Mcs_Run && !mcs.op.pending && (state == STATE_IDLE || state == STATE_JOG) &&
       core.count == 0 && !st_timed_pending()) {
        for(uint_fast8_t idx = 0; idx < 3 + MCS_ROT; idx++) {
            int32_t want = nm_to_steps(idx < 3 ? mcs.prev_nm[idx] : mcs.prev_rot[idx - 3], idx);
            if(idx < 3 && mcs.spl.acc)
                want = mcs.spl.at[idx];             // a joined spline piece still gathered: it waits at that piece's start
            if(sys.position[idx] - want > 1 || want - sys.position[idx] > 1) {
                snprintf(mcs.why, sizeof(mcs.why), "the machine moved while the job waited, record %lu: resend "
                         "from there", (unsigned long)mcs.read);
                stop(mcs.why);
                break;
            }
        }
    }

    if(mcs.phase == Mcs_Run && !mcs.op.pending) {
        // A cycle that ended while the job goes on starts again: records arrived after the start, or the
        // stepper ran dry while motioncore was still moving (an underrun, counted in $MC; must not happen,
        // and on the G-code path grblHAL restarts the same way, from the blocks still queued). Segments may
        // already wait in the stepper's buffer: the grblHAL side can hand one over after the stepper flagged the end
        // of the cycle and before grblHAL went idle.
        mc_state ms = mc_adapter_state();
        // At rest within the job (waiting for records, between ops), the parser and grblHAL's planner keep the
        // machine's position: a jog or a typed move while it waits is planned from where the machine is.
        if(state == STATE_IDLE && core.count == 0 && !st_timed_pending() && !plan_get_current_block() &&
           (ms == MC_DONE || ms == MC_IDLE))
            sync_position();
        // (st_timed_pending: the job's last segments queued after that flag, every record read and motioncore done;
        // without it the job never came to its end)
        if(state == STATE_IDLE && (st_timed_pending() || mcs.read < mcs.stored || ms == MC_RUNNING || ms == MC_PAUSING)) {
            bool go = st_timed_pending() || mc_adapter_prime();
            if(go)
                system_set_exec_state_flag(EXEC_CYCLE_START);
        }
        // The end record read and everything executed: the job is done.
        if(mcs.end_seen && state == STATE_IDLE && !st_timed_pending() &&
           (mc_adapter_state() == MC_DONE || mc_adapter_state() == MC_IDLE)) {
            if(give_back()) {
                msg_poll(true);                             // messages with no move after them: at the end
                mcs.phase = Mcs_Done;
            }
        }
    }
    // An ended job gives motioncore back to grblHAL's planner once none of its motion is left; at rest, or with a
    // jog waiting in the planner (state JOG), which then runs as grblHAL's.
    // (A move waiting in grblHAL's planner was planned from the position synced at rest, below: it runs as planned,
    // and the parser and planner are synced again after it.)
    if(mcs.phase != Mcs_Run && mcs.src_held && (state == STATE_IDLE || state == STATE_JOG) && !st_timed_pending() &&
       core.count == 0) {
        if(state == STATE_IDLE && !plan_get_current_block())
            give_back();
        else if(mc_adapter_set_source(NULL)) {
            mcs.src_held = false;
            mcs.resync = true;
        }
    }
    if(mcs.resync && !mcs.src_held && state == STATE_IDLE && !st_timed_pending() && !plan_get_current_block()) {
        sync_position();
        mcs.resync = false;
    }
    position_guard(state);
    probe_spindle_lock();
}

// ---- commands -----------------------------------------------------------------------------------

static status_code_t mcs_command (sys_state_t state, char *line)
{
    if(!strncmp(line, "MCP", 3) && (!line[3] || line[3] == '='))
        return mcp_command(line + 3);
    if(strncmp(line, "MCS", 3) || (line[3] && line[3] != '='))
        return mcs_next_unknown_sys_command ? mcs_next_unknown_sys_command(state, line) : Status_Unhandled;

    static char buf[480];                // not on the stack (see mc_fstr)
    const char *arg = line[3] == '=' ? line + 4 : "";

    if(!*arg) {
        // The stamp first: limits_stamp() runs 20 numbers through mc_fstr's ring of 8 buffers, so as an argument of
        // the same snprintf it overwrote the shift's (x86 gcc evaluates it after; found in testing)
        uint32_t stamp_here = limits_stamp();
        snprintf(buf, sizeof(buf), "[MCS:%s|stored=%lu|read=%lu|retired=%lu|stamp=%08lx/%08lx"
                 "|ops=%lu,%lu,%lu,%lu|unchanged=%lu|op=%s|pause=%s|shift=%s|stale=%d|cont=%d|changed=%lu|stop=%s"
                 "|kinds=" MCS_KINDS "|stops=" MCS_STOPS "|rotary=%d,%lu|axcurve=" MCS_AXC_LAYOUTS ",%lu%s%s]",
                 mcs_phase_name[mcs.phase], (unsigned long)mcs.stored, (unsigned long)mcs.read,
                 (unsigned long)mcs.retired, (unsigned long)mcs.stamp_spool, (unsigned long)stamp_here,
                 (unsigned long)mcs.n_spindle, (unsigned long)mcs.n_coolant, (unsigned long)mcs.n_dwell,
                 (unsigned long)mcs.n_tool, (unsigned long)mcs.n_unchanged,
                 !mcs.op.pending ? "none" : mcs.op.handed ? "handed" : "waiting", mcs_pause_name[pz.state],
                 mc_fstr((double)mcs.shift_nm * 1e-6, 4), (int)mcs.stale, (int)mcs.cont, (unsigned long)mcs.n_changed,
                 mcs_stop_name[pz.state != Pause_None ? mcs.stop_by : (mcs.sb_hold && mcs.phase == Mcs_Run ? Stop_Single
                                                                                                        : Stop_None)],
                 (int)MCS_ROT, (unsigned long)mcs.n_rotary, (unsigned long)mcs.axc.n, mcs.error ? "|error=" : "", mcs.error ? mcs.error : "");
        hal.stream.write(buf);
        hal.stream.write(ASCII_EOL);
        if(pz.state != Pause_None) {
            snprintf(buf, sizeof(buf), "[MCSP:%s|record=%lu|at=%s|stop=%s,%s,%s|tool=%d|no_lift=%d|spindle=%d,%s|coolant=%u"
                     "|step=%u|warm=%u/%u]", mcs_pause_name[pz.state], (unsigned long)pz.seq, mc_fstr(pz.u, 4),
                     mc_fstr((double)pz.stop_nm[0] * 1e-6, 3), mc_fstr((double)pz.stop_nm[1] * 1e-6, 3),
                     mc_fstr((double)pz.stop_nm[2] * 1e-6, 3), (int)pz.tool, (int)pz.no_lift, (int)pz.sp_on,
                     mc_fstr(pz.rpm, 0), (unsigned)pz.coolant, (unsigned)pz.step, (unsigned)pz.warm_i, (unsigned)pz.warm_n);
            hal.stream.write(buf);
            hal.stream.write(ASCII_EOL);
        }
#if MCS_STORE_SD
        mc_spool_sd_report(buf, sizeof(buf));
        hal.stream.write(buf);
        hal.stream.write(ASCII_EOL);
        mc_spool_sd_parts_report(buf, sizeof(buf));
        hal.stream.write(buf);
        hal.stream.write(ASCII_EOL);
        mc_spool_sd_probe_report(buf, sizeof(buf));
        hal.stream.write(buf);
        hal.stream.write(ASCII_EOL);
        mc_spool_sd_card_report(buf, sizeof(buf));
        hal.stream.write(buf);
        hal.stream.write(ASCII_EOL);
        mc_spool_sd_wd_report(buf, sizeof(buf));
        hal.stream.write(buf);
        hal.stream.write(ASCII_EOL);
#endif
        snprintf(buf, sizeof(buf), "[MCPOS:checks=%lu|plan_bad=%lu|gc_bad=%lu|fixed=%lu|worst_mm=%s]",
                 (unsigned long)pg.checks, (unsigned long)pg.plan_bad, (unsigned long)pg.gc_bad, (unsigned long)pg.fixed,
                 mc_fstr(pg.worst_mm, 4));
        hal.stream.write(buf);
        hal.stream.write(ASCII_EOL);
        return Status_OK;
    }
    if(!strncmp(arg, "TRACEDUMP=", 10) || !strncmp(arg, "TRACE", 5)) {
#if MCS_STORE_SD
        const char *why = !strncmp(arg, "TRACEDUMP=", 10) ? trace_dump(arg + 10) : trace_command(arg + 5);
        if(why) {
            snprintf(buf, sizeof(buf), "[MSG:MCS %s refused: %s]", arg, why);
            hal.stream.write(buf);
            hal.stream.write(ASCII_EOL);
            return Status_InvalidStatement;
        }
        return Status_OK;
#else
        return Status_InvalidStatement;
#endif
    }
    if(!strcmp(arg, "STEP")) {
        // Single block: the next line (and with single block off, the rest of the job).
        if(mcs.phase != Mcs_Run || !mcs.sb_hold || pz.state != Pause_None) {
            hal.stream.write("[MSG:MCS STEP refused: not stopped by single block]" ASCII_EOL);
            return Status_InvalidStatement;
        }
        mcs.sb_hold = false;
        return Status_OK;
    }
    if(!strcmp(arg, "PAUSE") || !strcmp(arg, "TOOL") || !strcmp(arg, "STOP") || !strcmp(arg, "CONT") ||
       !strncmp(arg, "RESUME", 6)) {
        const char *why = pause_command(arg);
        if(why) {
            mcs_refused = true;
            snprintf(buf, sizeof(buf), "[MSG:MCS %s refused: %s]", arg, why);
            hal.stream.write(buf);
            hal.stream.write(ASCII_EOL);
            return Status_InvalidStatement;
        }
        return Status_OK;
    }
#if MCS_STORE_SD
    if(!strcmp(arg, "GAUGE")) {
        mc_spool_sd_wd_reset();
        return Status_OK;
    }
    if(!strcmp(arg, "CARDTEST")) {
        // the card check again: it writes over the spool file's start, so only with nothing stored
        if(mcs.phase == Mcs_Run || mcs.stored)
            return Status_IdleError;
        return mc_spool_sd_card_test() ? Status_OK : Status_InvalidStatement;
    }
#endif
    if(!strcmp(arg, "CLEAR")) {
        if(mcs.phase == Mcs_Run)
            return Status_IdleError;
        // An ended job not yet at rest (an alarm not cleared, a hold not complete) still has motioncore: what gives
        // it back to
        // grblHAL stays (wiped, no jog or G-code move ran any more).
        bool src_held = mcs.src_held, halting = mcs.halting, resync = mcs.resync;
        memset(&mcs, 0, sizeof(mcs));
        mcs.src_held = src_held;
        mcs.halting = halting;
        mcs.resync = resync;
        store_clear();
        return Status_OK;
    }
#if MCS_STORE_SD
#if MC_BENCH_WATCHDOG
    if(!strncmp(arg, "TESTCARD=", 9)) {
        // Bench only: the card as if pulled (OFF: its data line reads high; LOW: it reads low), and back (ON)
        const char *a = arg + 9;
        if(strcmp(a, "OFF") && strcmp(a, "LOW") && strcmp(a, "ON"))
            return Status_InvalidStatement;
        mc_spool_sd_test_pull(!strcmp(a, "OFF") ? 1 : !strcmp(a, "LOW") ? 2 : 0);
        return Status_OK;
    }
#endif
    if(!strcmp(arg, "SDMISS")) {
        mc_spool_sd_miss_report();
        return Status_OK;
    }
    if(!strcmp(arg, "USBCPU")) {
        mc_spool_sd_usb_cpu_report();
        return Status_OK;
    }
#endif
    if(!strcmp(arg, "PROBES")) {
        plog_report();
        return Status_OK;
    }
    {
        status_code_t hs = mc_home_command(arg);       // $MCS=HOME, TESTHOME (mc_home.c)
        if(hs != Status_Unhandled)
            return hs;
    }
#if MC_BENCH_WATCHDOG
    if(!strncmp(arg, "TESTSURFACE=", 12)) {
        // Bench and sim only: a pretend surface for the probe input (protected moves, probe records), step-exact as
        // the stepper interrupt reads it: TESTSURFACE=Z<-5 touches while machine Z is at or below -5 (X>-50: at or
        // above); =OFF gives the input back. Probing toward only (G38.4/.5 see it as a G38.2/.3 would).
        const char *a = arg + 12, *e;
        if(!strcmp(a, "OFF")) {
            tsf.on = false;
            return Status_OK;
        }
        if((a[0] != 'X' && a[0] != 'Y' && a[0] != 'Z') || (a[1] != '<' && a[1] != '>'))
            return Status_InvalidStatement;
        bool neg = a[2] == '-';
        float mm = number(a + 2 + neg, &e);
        if(e == a + 2 + neg || *e)
            return Status_BadNumberFormat;
        if(!tsf_next) {
            tsf_next = hal.probe.get_state;
            hal.probe.get_state = tsf_get_state;
        }
        tsf.on = false;
        tsf.axis = (uint8_t)(a[0] - 'X');
        tsf.above = a[1] == '>';
        tsf.at = (int32_t)lroundf((neg ? -mm : mm) * settings.axis[tsf.axis].steps_per_mm);
        tsf.on = true;
        return Status_OK;
    }
    if(!strcmp(arg, "TESTTRAVEL") || !strcmp(arg, "TESTTRAVEL=OFF")) {
        // Bench and sim only (no homing switches there): X, Y and Z taken as homed with soft limits on, the envelope
        // from $130-$132 as homing would set it; =OFF gives grblHAL's own state back (not homed, its soft limits).
        static axes_signals_t homed_was, soft_was;
        static bool on;
        if(arg[10] == '\0') {
            if(!on) {
                homed_was = sys.homed;
                soft_was = sys.soft_limits;
                on = true;
            }
            sys.homed.mask |= 0x07;
            sys.soft_limits.mask |= 0x07;
            limits_set_work_envelope();
            snprintf(buf, sizeof(buf), "[MCS:TESTTRAVEL|x=%s..%s|y=%s..%s|z=%s..%s]",
                     mc_fstr(sys.work_envelope.min.values[0], 3), mc_fstr(sys.work_envelope.max.values[0], 3),
                     mc_fstr(sys.work_envelope.min.values[1], 3), mc_fstr(sys.work_envelope.max.values[1], 3),
                     mc_fstr(sys.work_envelope.min.values[2], 3), mc_fstr(sys.work_envelope.max.values[2], 3));
            hal.stream.write(buf);
            hal.stream.write(ASCII_EOL);
        } else if(on) {
            sys.homed = homed_was;
            sys.soft_limits = soft_was;
            limits_set_work_envelope();
            on = false;
        }
        return Status_OK;
    }
#endif
    if(!strncmp(arg, "RUN", 3)) {
#if MC_BENCH_WATCHDOG
        {   // the bench's one-shot nudge ($MCTEST=NUDGE, mc_bench_a7.c): the machine really moves first
            extern float mc_bench_nudge[3];
            extern bool mc_bench_nudge_armed;
            if(mc_bench_nudge_armed && state_get() == STATE_IDLE) {
                static char t[72];
                mc_bench_nudge_armed = false;
                snprintf(t, sizeof(t), "G91G0X%sY%sZ%s", mc_fstr(mc_bench_nudge[0], 4), mc_fstr(mc_bench_nudge[1], 4),
                         mc_fstr(mc_bench_nudge[2], 4));
                if(gc_execute_block(t) == Status_OK)
                    protocol_buffer_synchronize();
                strcpy(t, "G90");
                gc_execute_block(t);
            }
        }
#endif
        // $MCS=RUN X.. Y.. Z..: the machine position the PC built the spool's first move from (machine mm; grblHAL
        // hands the line over upper case without spaces). Not where the machine is: refused, both named (the position
        // guard's start check; the words are optional, so a sender without them runs as before).
        const char *a = arg + 3, *why = NULL;
        static char where[120];
#if MC_REFUSE_SETUP
        if(mcs_refused_setup)
            why = "a code for another setup was refused before: reset first";
#endif
        double want[3], have[3];
        bool given[3] = { false, false, false };
        while(*a && !why) {
            if(*a == ' ') {                 // spaces between the words (grblHAL strips them only up to the '=')
                a++;
                continue;
            }
            int idx = *a == 'X' ? 0 : *a == 'Y' ? 1 : *a == 'Z' ? 2 : -1;
            const char *e;
            bool neg = a[1] == '-';
            if(idx < 0 || given[idx])
                why = "RUN takes X, Y and Z: the position the spool was built from";
            else {
                float v = number(a + 1 + (neg || a[1] == '+'), &e);
                if(e == a + 1 + (neg || a[1] == '+'))
                    why = "RUN: a bad number";
                want[idx] = neg ? -v : v;
                given[idx] = true;
                a = e;
            }
        }
        for(uint_fast8_t idx = 0; idx < 3; idx++)          // all three first: the message names them all (Sender's
            have[idx] = (double)sys.position[idx] / settings.axis[idx].steps_per_mm;   // run: Y and Z were unset)
        for(uint_fast8_t idx = 0; idx < 3 && !why; idx++) {
            if(given[idx] && fabs(have[idx] - want[idx]) > 0.005) {
                snprintf(where, sizeof(where), "the spool starts at %s,%s,%s but the machine is at %s,%s,%s",
                         mc_fstr(given[0] ? want[0] : have[0], 3), mc_fstr(given[1] ? want[1] : have[1], 3),
                         mc_fstr(given[2] ? want[2] : have[2], 3), mc_fstr(have[0], 3), mc_fstr(have[1], 3),
                         mc_fstr(have[2], 3));
                why = where;
            }
        }
        if(!why)
            why = run();
        if(why) {
            snprintf(buf, sizeof(buf), "[MSG:MCS refused: %s]", why);
            hal.stream.write(buf);
            hal.stream.write(ASCII_EOL);
            return Status_InvalidStatement;
        }
        return Status_OK;
    }
    if(arg[0] == 'W') {
        char *e;
        unsigned long seq = strtoul(arg + 1, &e, 10);
        while(*e == ' ')
            e++;
        uint8_t blob[2 * MCS_RECORD_SIZE];
        int n = b64_decode(e, blob, sizeof(blob));
        if(n <= 0 || n % MCS_RECORD_SIZE || seq != mcs.stored + 1)
            return Status_InvalidStatement;
        for(int k = 0; k < n / MCS_RECORD_SIZE; k++) {
            mcs_record_t r;
            memcpy(&r, blob + k * MCS_RECORD_SIZE, sizeof(r));
            if(r.seq != seq + (unsigned long)k || !record_ok(&r))
                return Status_InvalidStatement;
            bool put = store_put(&r);
#if MCS_STORE_SD
            if(!put && mc_spool_sd_can_take()) {
                // the card is behind: hold this line (motion goes on meanwhile; the sender's character counting
                // holds back the next), as the flash store does
                // (a card that fails meanwhile refuses it: before, this waited for good and no line was answered)
                while(!(put = store_put(&r)) && mc_spool_sd_can_take()) {
                    if(!fl_wait_step())
                        return Status_Reset;
                }
            }
#endif
            if(!put)
                return Status_InvalidStatement;
            mcs.stored++;
            if(r.kind == McsKind_End)
                mcs.end_stored = true;
        }
        return Status_OK;
    }

    return Status_InvalidStatement;
}

static void mcs_report_options (bool newopt)
{
    mcs_next_report_options(newopt);
    if(!newopt)
        report_plugin("motioncore spool (spool-motioncore, FIX64)", "0.1");
}

// For other plugins (the Flight Recorder, which declares it weak): the spool's job. Returns 0 with no job, 1 while
// it runs, 2 when it is done, 3 when it ended early (an error, a reset, a tool length change: $MCS says why), 4 while
// it is paused (stopping, paused or resuming: the machine is the operator's, nothing streams).
// *executing: the record being executed (records 1..stored; 1 is the header). *complete: the whole job, its end
// record included, is in the spool, so the job no longer needs the sender (as a file run from an SD card).
int mc_spool_job (uint32_t *executing, bool *complete)
{
    if(executing)
        *executing = mcs.retired + 1 > mcs.stored ? mcs.stored : mcs.retired + 1;
    if(complete)
        *complete = mcs.end_stored;
    switch(mcs.phase) {
        case Mcs_Run:   return pz.state != Pause_None ? 4 : 1;
        case Mcs_Done:  return 2;
        case Mcs_Error: return 3;
        default:        return 0;
    }
}

// For the Flight Recorder (weak there): a running job at rest that has run every record it has, waiting for more. Its
// "nothing queued" after a lost link (the record then follows the spool until it stops, not the moment the link went).
bool mc_spool_starved (void)
{
    return mcs.phase == Mcs_Run && pz.state == Pause_None && !mcs.op.pending && mcs.read >= mcs.stored &&
           state_get() == STATE_IDLE && core.count == 0 && !st_timed_pending() &&
           (mc_adapter_state() == MC_DONE || mc_adapter_state() == MC_IDLE);
}

// For the Flight Recorder (weak there): the spool sees to a lost link itself ($799), so the recorder neither shuts the
// input (the sender may come back and go on sending) nor lifts or stops the job.
bool mc_spool_minds_link (void)
{
    return mcp_link_s() != 0;
}

void mc_spool_init (void)
{
    if((mcs_nvs = nvs_alloc(sizeof(mcs_settings_t))))
        settings_register(&mcs_setting_details);
    else
        mcs_settings_defaults();            // no room in the settings store: the defaults, not kept
    store_init();
    mc_home_init();
    mcs_next_unknown_sys_command = grbl.on_unknown_sys_command;
    grbl.on_unknown_sys_command = mcs_command;
#if MCS_STORE_SD
    mcs_next_execute_delay = grbl.on_execute_delay;
    grbl.on_execute_delay = mcs_execute_delay;
#endif
    mcs_next_execute_realtime = grbl.on_execute_realtime;
    grbl.on_execute_realtime = mcs_execute_realtime;
    mcs_next_reset = grbl.on_reset;
    grbl.on_reset = mcs_on_reset;
    mcs_next_driver_reset = hal.driver_reset;
    hal.driver_reset = mcs_on_driver_reset;
    mcs_next_report_options = grbl.on_report_options;
    grbl.on_report_options = mcs_report_options;
#if MC_REFUSE_SETUP
    mc_refuse_init();
#endif
}

// The machine profile's copy and the settings after the spool's block.
#include "mc_profile.c"
// The tick trace (the commissioning kit).
#include "mc_trace.c"
#include "mc_home.c"     // the homing trip report ([MCHOME], $MCS=HOME)
#if MC_REFUSE_SETUP
#include "mc_refuse.c"
#endif

#endif
