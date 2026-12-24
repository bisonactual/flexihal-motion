// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_adapter.c - motioncore as grblHAL's motion planner (spool-motioncore)

  The one file that knows grblHAL. The core's side of it is a few small changes in grbl/ (marked spool-motioncore);
  motioncore itself (mc_core.c, mc_profile_scurve.c, mc_curve.c) knows nothing of grblHAL.

  How it works:
  - grblHAL's planner buffer stays the queue. The parser, mc_line(), jogging and probing fill it as usual,
    and every core check for queued motion (cycle start, buffer sync, hold, Bf in the ? report) still
    sees it. This adapter takes each new block as one motioncore piece (length, programmed feed, the
    axis-limited rate as the physics ceiling, the junction speed as the pinch), and discards the block
    when motioncore retires the piece, as grblHAL's own prep does when it has prepared a block. A spool job
    (mc_spool.c) hands it pieces instead, through a piece source (mc_adapter.h).
  - Each tick of motioncore (1 kHz plan time) becomes one timed segment for the stepper: the steps from the
    last position to the position at the new s along the pieces' own geometry, over 1 ms.
  - Feed hold and motion cancel (jog cancel, probe latch) are motioncore pauses: a jerk-limited stop
    replanned from the true (v, a). The hold completes when the stepper has run dry at rest, as stock.
    Resume replans from rest. A cancel then discards the queue (plan_reset() -> mc_flush()).
  - Each piece carries the acceleration and jerk grblHAL computes for its block from the axes it moves, and an
  override class: feed blocks follow the feed override, rapids the
    rapid override (queued ones included), blocks grblHAL marks no-feed-override neither. Probe moves carry a jerk
    whose ramp fits one tick: no jerk limiting.
  - System motions (homing, parking) stay with grblHAL's own prep.

  Two sides. The planner side owns motioncore: the core, the pieces' geometry, the tick and the segments it makes (the
  c1_ functions). The grblHAL side owns the planner or the spool source, the stepper's segment buffer, grblHAL's state,
  hold, override and probe flags, and retiring blocks (the c0_ functions). It tells the planner side what to do with
  commands (pieces, pause, resume, overrides, sync, reset); the planner side publishes its state, the pieces it retired
  and the commands it applied. Both run in grblHAL's foreground, from st_prep_buffer(): commands are applied as they
  are posted and each tick's segments go straight to the stepper.

  Spindle-synchronised motion (G33, G76, G95 feed per revolution, rigid tapping) is rejected with an error: a
  motioncore build keeps grblHAL's spindle sync compiled out, so the parser answers
  those commands with error:20. Thread milling is ordinary helical arcs and runs through motioncore.

  Not done: laser power following the velocity (M4), trimming the queued segments on a probe latch.

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).
*/

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "grbl/hal.h"
#include "grbl/planner.h"
#include "grbl/protocol.h"
#include "grbl/report.h"
#include "grbl/settings.h"
#include "grbl/state_machine.h"
#include "grbl/stepper.h"
#include "grbl/system.h"

#include "motioncore.h"
#include "mc_curve.h"
#include "mc_adapter.h"
#if MCS_STORE_SD
#include "mc_spool_sd.h"
#endif

// Numbers in reports without printf's %f: newlib's float formatting allocates on the heap and needs a deep stack,
// and on the A7 grblHAL's heap runs right up to the stack (the first runs hung in $MC and $MCS). Rounded to
// `dec` places as "%.<dec>f" does: an exact tie goes to even (for a float's value times 10^dec, at most 1000, the
// product is exact in double, so this matches printf digit for digit; the limits stamp depends on that). A ring of
// buffers, so several fit in one snprintf.
static const char *mc_fstr (double v, int dec)
{
    static char ring[8][24];
    static uint8_t next;
    char *b = ring[next++ & 7], tmp[24];
    double scale = 1.0;
    for(int i = 0; i < dec; i++)
        scale *= 10.0;
    bool neg = v < 0.0;
    double r = (neg ? -v : v) * scale, f = floor(r);
    if(r - f > 0.5 || (r - f == 0.5 && fmod(f, 2.0) != 0.0))
        f += 1.0;
    // digits by hand: newlib-nano's printf has no %f and no long long
    int n = 0;
    do {
        double q = floor(f / 10.0);
        tmp[n++] = (char)('0' + (int)(f - q * 10.0));
        f = q;
        if(n == dec)
            tmp[n++] = '.';
    } while((f > 0.0 || n <= dec) && n < (int)sizeof(tmp) - 2);
    if(dec > 0 && tmp[n - 1] == '.')
        tmp[n++] = '0';
    int o = 0;
    if(neg)
        b[o++] = '-';
    while(n)
        b[o++] = tmp[--n];
    b[o] = '\0';
    return b;
}

#ifndef ST_TIMED_SEGMENTS
#error "mc_adapter needs this repository's changes in grbl/ (ST_TIMED_SEGMENTS)"
#endif
#if !ENABLE_JERK_ACCELERATION
#error "mc_adapter reads the per-axis jerk settings ($800-$802): build with ENABLE_JERK_ACCELERATION=1"
#endif
#if SPINDLE_SYNC_ENABLE
// With motioncore as the planner, spindle-synchronised motion is rejected with an error.
// With sync compiled out the parser does that (error:20); compiled in, such a block would reach the queue and
// motioncore would never run it.
#error "a motioncore build keeps SPINDLE_SYNC_ENABLE off: spindle-synchronised motion is rejected"
#endif

#define MC_DT 0.001f            // plan time per tick, and per timed segment
// Spline spans held for the pieces in motioncore's ring: 96 bytes
// each. Also the spline lookahead: a source hands no span while the ring is full. A piece covers at most 8 (the PC's
// rule), so it must be above 8.
#ifndef MC_SPANS
#define MC_SPANS 64u
#endif
#define MC_MAX_SPLITS 3         // corners a tick may be split at (the stepper needs a slot for each)
// Segments queued ahead while a probe move runs; 0 = no limit, the full buffer. Measured with
// 8 in grblHAL's simulator: overtravel below stock on every probe, but with motioncore ticking in grblHAL's
// foreground the stepper now and then ran dry mid-probe, which grblHAL takes for the end of the move (1 probe
// in 6 runs). So it is off there. On the A7, a real
// single-core board, measured: the
// foreground's longest gap while probing 0.1 ms on USB and 0.2 ms with telnet live, 0 of 2.9 million passes at 4 ms;
// with 8 every probe move ran its length. So on there too; the sim's foreground keeps 0.
#ifndef MC_PROBE_LEAD
#define MC_PROBE_LEAD 8
#endif

// A piece's geometry in steps, in motioncore's ring order: geo[k] goes with core.ring[k] (the same slot: both
// are pushed together and emptied together by a reset, mc_init and mc_flush start the ring at 0). What
// motioncore already holds is not copied (it saves RAM): a piece's
// length is core.ring[k].len, whose slot keeps it until the next push, after the adapter has let the piece go
// too; the path position of a piece's start is the sum of the lengths before it, kept for the oldest piece
// (g_s0) and summed forward in the order feeding summed them, so each piece gets the same double as when it
// was stored. Arcs (spool path) keep their plane, centre (mm) and sweep; the radius and start angle are
// worked out from the start and the centre as feeding did, once per piece (arc_of). The axes outside the
// plane move linearly (start + delta * u). 64 bytes with 4 axes on the M4 and in the sim (96 before).
// Spline pieces keep in c0 the distance into their first span where they start, and in sp that span's number
// (spans received since the last reset; spans[sp % MC_SPANS]).
typedef struct {
    int32_t start[N_AXIS];
    int32_t delta[N_AXIS];
    double c0, c1, sweep;
    uint8_t kind;               // mc_piece_kind_t
    uint8_t ax0, ax1;
    uint32_t sp;
} piece_t;

// A spline span as the planner side holds it: P0 exact (nm), the span relative to it in float32 (mc_curve.h), its length
// in the pieces' measure, its record (the tag a hold reports).
// Or an axis curve (McPiece_Axes pieces only): every axis from its exact start, its Bezier points from there in
// float32. A 200 mm span's
// float32 rounds at 8 nm.
typedef struct {
    union {
        struct {
            int64_t p0[3];
            mc_bez z;
        };
        struct {
            int64_t p0[N_AXIS];
            float d[3][N_AXIS];
        } axc;
    };
    double len;
    uint32_t tag;
} span_t;

// ---- commands, the grblHAL side -> the planner side
// -----------------------------------------------------------------------

typedef enum {
    Cmd_Piece = 0,              // g (s0 set by the planner side), seg, v_join, log_id
    Cmd_Pause,                  // feed hold, motion cancel or probe latch: if running
    Cmd_Resume,                 // cycle start after a hold: if paused or pausing
    Cmd_Ovr,                    // feed override, percent in value
    Cmd_Rovr,                   // rapid override, percent in value
    Cmd_Sync,                   // before the first piece of a motion: limits; position if flag (stepper idle)
    Cmd_Reset,                  // flag: keep the position (a flush at rest); pos, lim, value/value2 overrides
    Cmd_Span                    // S4: a spline span (sp) for the spline pieces after it
} cmd_kind_t;

typedef struct {
    uint8_t kind;
    uint8_t flag;
    uint8_t value, value2;
    uint32_t epoch;             // Reset: the epoch it starts
    uint32_t log_id;            // Piece: line number (G-code) or record seq (spool: the source's tag), for the
                                // tick log and for retiring it
    int32_t pos[N_AXIS];
    mc_lim lim;
    mc_real v_join;
    mc_seg seg;
    union {
        piece_t g;
        span_t sp;
    };
} cmd_t;

// ---- the planner side's side: motioncore and the geometry ---------------------------------------------------------

static mc_core core;
static piece_t geo[MC_RING_CAP];
static uint32_t g_tail, g_count;        // pieces in motioncore's ring, mirrored
static uint32_t pushed, retired;        // since the last reset
static mc_lpos g_s0;                    // path position where geo[g_tail] starts
static struct {                         // the arc being interpolated: its radius and start angle
    bool valid;
    uint32_t id;                        // the piece's number since the last reset (retired + its place)
    double r, th0;
} arc_c;
static span_t spans[MC_SPANS];          // S4: spline spans, spans[k % MC_SPANS] the k-th since the last reset
static uint32_t sp_head, sp_tail;       // spans received, spans freed (since the last reset)
static uint32_t sp_claimed;             // spans the pushed spline pieces may use: those received before the last one
static struct { bool valid; uint32_t k; mc_real u; } sp_hint;   // the last span evaluated, and its parameter
static mc_lpos feed_s;                  // path position where the last pushed piece ends
// Synchronised outputs (M62/M63): which piece (its number since the last reset) switches which ports, oldest first.
#define MC_OUT_Q 8
static struct { uint32_t piece, tag; uint8_t n, port[2]; bool on[2], notify; } out_q[MC_OUT_Q];
static uint32_t out_head, out_tail;
// Pieces marked notify that the motion reached (their tags), for the spool's messages: written by the tick, read by
// the foreground (mc_adapter_reached).
#define MC_REACH_Q 8                    // the spool holds 8 messages at most: never full
static volatile struct { uint32_t tag, seg; } reach_q[MC_REACH_Q];
static volatile uint32_t reach_head, reach_tail;
// Every timed segment's tag is its number (never 0): the stepper's executing one (st_timed_exec_tag) says how far the
// machine is, so a message is shown as the stepper starts its piece's first segment, as grblHAL shows its own.
static uint32_t seg_no;
#if defined(ST_TIMED_OUTPUTS) && GRBL_BUILD < 20261107
// The A7's core runs a block's output commands in the stepper interrupt and frees nothing (the planner frees its own
// blocks' lists): ours come from a ring, reused long after the stepper rthem (16 entries, 2 per piece at most).
#define MC_OUT_POOL 16
static output_command_t out_pool[MC_OUT_POOL];
static uint32_t out_pool_i;
#endif
static mc_lpos last_s;                  // path position at the end of the last tick
static int32_t out_pos[N_AXIS];         // steps at the end of the last segment made
static bool c1_streaming;               // segments made while motioncore moves (the tick log is flushed after)

// ---- the grblHAL side's side: grblHAL ----------------------------------------------------------------------------

static const mc_source_t *src;          // a spool job's piece source; NULL = grblHAL's planner
static plan_block_t *last_fed;          // newest planner block handed to motioncore
static int32_t feed_end[N_AXIS];        // steps where the last posted piece ends
static uint32_t posted, retired0;       // pieces posted and retired (this epoch)
static uint32_t tags[MC_RING_CAP];      // the source's tags of the posted pieces, for retiring them
static uint32_t epoch;                  // counts resets
static uint8_t last_feed_ovr = 100, last_rapid_ovr = 100;
static bool streaming;                  // segments handed to the stepper while motioncore moves
static bool probing;                    // a probe move was running at the last prep
static bool latch_pending;              // paused on a probe latch, grblHAL's hold not seen yet
static bool probe_lead_on;              // a probe move runs, or its latch stop does: the short lead holds
static bool pause_posted;               // a pause was posted and the planner side still shows RUNNING
static bool resume_posted;              // a resume was posted and the planner side still shows PAUSED or PAUSING

static struct {
    uint32_t ticks, segments, waits, underruns, holds, resumes, flushes, resets, overrides;
    uint32_t corners;                   // ticks split at a corner, so the path passes it exactly
    uint32_t corner_cuts;               // corners a tick had no slot for (must stay 0)
    uint32_t refused_sync;              // spindle-synchronised blocks met (deferred)
    uint32_t abc_pieces;                // pieces moving A/B/C (their own limits are not applied)
    uint32_t push_failures;             // pieces motioncore refused (must stay 0)
    uint32_t s0_breaks;                 // syncs with geometry held: where a piece starts is no longer the sum
                                        // of the lengths before it (must stay 0)
    mc_real v_peak;
} st;

static on_unknown_sys_command_ptr on_unknown_sys_command;
static on_report_options_ptr on_report_options;

#define TLOG(...) ((void)0)


// ---- between the sides ---------------------------------------------------------------------------------

#define C1_CHARGE(fixed) ((void)0)

// The grblHAL side's view of the planner side.
static bool c1_valid (void)
{
    return true;
}

static mc_state c1_state (void)
{
    return core.state;
}

static uint32_t c1_retired (void)
{
    return retired;
}

static bool c1_moving (void)
{
    mc_state s = c1_state();

    return s == MC_RUNNING || s == MC_PAUSING;
}

static uint32_t in_flight (void)
{
    return posted - c1_retired();
}

static uint32_t sp_posted;              // the grblHAL side: spline spans posted (this epoch)

static uint32_t c1_sp_freed (void)
{
    return sp_tail;
}

static uint32_t outs_posted;            // the grblHAL side: pieces with outputs or a message posted (this epoch)

// ---- limits --------------------------------------------------------------------------------------

// The core's limits: a speed cap no direction can exceed (each piece carries its own axis-limited rate as a
// ceiling), and the smallest acceleration and jerk of X, Y and Z, which only apply where a piece has none of
// its own (a jog's jerk). Read before the first piece of every motion, so $ changes made at idle take effect.
static mc_lim c0_limits (void)
{
    mc_lim lim = { 0.0f, 1e30f, 1e30f };
    float v2 = 0.0f;

    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        v2 += settings.axis[idx].max_rate * settings.axis[idx].max_rate;
    // Every piece carries its block's axis-limited rate as its ceiling; the core's cap only bounds all axes
    // at once (the largest axis rate alone would clip diagonals below what their axes allow).
    lim.v_max = sqrtf(v2) / 60.0f;
    for(uint_fast8_t idx = 0; idx < 3; idx++) {
        lim.a_max = fminf(lim.a_max, settings.axis[idx].acceleration / 3600.0f);
        lim.j_max = fminf(lim.j_max, settings.axis[idx].jerk / 216000.0f);
    }

    return lim;
}

static void c1_set_limits (const mc_lim *lim)
{
    if(memcmp(lim, &core.lim, sizeof(*lim)))
        TLOG("L %.9g %.9g %.9g\n", (double)lim->v_max, (double)lim->a_max, (double)lim->j_max);
    core.lim = *lim;
}

// ---- the planner side: segments ------------------------------------------------------------------------------------

static bool emit (const int32_t *delta, const int32_t *adj, float duration, float rate_mm_min, uint32_t tag)
{
#ifdef ST_TIMED_ADJ
    if(!st_timed_push_adj(delta, adj, duration, rate_mm_min, tag))
#else
    if(!st_timed_push(delta, duration, rate_mm_min, tag))
#endif
        return false;
    streaming = true;
    return true;
}

// Backlash compensation. grblHAL's own (its backlash blocks,
// stepped uncounted) is off under motioncore (the core patch); measured before that: motioncore stepped grblHAL's
// backlash blocks and counted them, the position off by the backlash at each reversal, and a spool got none. Here:
// when an axis reverses, the motor is given its backlash ($160-...) in the new direction, ramped in over a few ticks
// (a raised cosine, long enough for the axis's acceleration: 2.2 sqrt(b/a), at least 10 ms) on top of the motion,
// the other axes not held; the steps are the motor's, not the tool's, so each segment carries them as pos_adjust,
// which the stepper takes off the counted position as the segment starts. The motor's offset: 0 after moving
// positive, -b after moving negative (grblHAL's sense; positive assumed at start).
static void trace_tick (const int32_t *target, const mc_sample *smp);    // mc_trace.c (the tick trace)
static void tr_event (int32_t type, int32_t v1, int32_t v2);

static struct {
    int32_t c[N_AXIS];          // backlash steps given to the motor so far (pushed; st_adjusted: executed)
    int32_t d[N_AXIS];          // where c goes: 0 or -b
    int32_t c0[N_AXIS];         // c when the ramp began
    uint16_t k[N_AXIS], n[N_AXIS];  // the ramp's tick and length (n 0: none)
    int8_t dir[N_AXIS];         // the axis's last direction (0: none yet, taken as positive)
    uint32_t reversals, steps;
} bl;

static void bl_ramp (uint_fast8_t idx)
{
    float spm = settings.axis[idx].steps_per_mm, a = settings.axis[idx].acceleration / 3600.0f;
    float T = 2.2f * sqrtf(fabsf((float)(bl.d[idx] - bl.c[idx])) / spm / (a > 0.0f ? a : 1.0f));

    bl.c0[idx] = bl.c[idx];
    bl.k[idx] = 0;
    bl.n[idx] = (uint16_t)ceilf((T < 0.010f ? 0.010f : T) / (float)MC_DT);
}

// After a reset (segments thrown away): the motor has what the stepper applied; a ramp cut short starts again.
static void bl_resync (void)
{
#ifdef ST_TIMED_ADJ
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
        bl.c[idx] = st_adjusted[idx];
        if(bl.c[idx] != bl.d[idx])
            bl_ramp(idx);
        else
            bl.n[idx] = 0;
    }
#endif
}

static bool push_segment (const int32_t *target, float duration, float rate_mm_min)
{
    int32_t delta[N_AXIS], adj[N_AXIS];
    uint32_t n = 0;
    bool any = false;

    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
        delta[idx] = target[idx] - out_pos[idx];
        n |= (uint32_t)delta[idx];
        adj[idx] = 0;
#ifdef ST_TIMED_ADJ
        int32_t b = (int32_t)lroundf(settings.axis[idx].backlash * settings.axis[idx].steps_per_mm);
        int8_t sgn = delta[idx] > 0 ? 1 : (delta[idx] < 0 ? -1 : 0);
        if(sgn && sgn != (bl.dir[idx] ? bl.dir[idx] : 1) && b > 0) {
            bl.reversals++;
            bl.d[idx] = sgn > 0 ? 0 : -b;
            bl_ramp(idx);
            tr_event(8 /* TRE_BACKLASH */, (int32_t)idx, bl.d[idx] - bl.c[idx]);
        }
        if(sgn)
            bl.dir[idx] = sgn;
        if(bl.n[idx]) {
            bl.k[idx]++;
            float x = bl.k[idx] >= bl.n[idx] ? 1.0f : 0.5f * (1.0f - cosf((float)M_PI * bl.k[idx] / bl.n[idx]));
            int32_t want = bl.c0[idx] + (int32_t)lroundf((float)(bl.d[idx] - bl.c0[idx]) * x);
            adj[idx] = want - bl.c[idx];
            bl.c[idx] = want;
            if(bl.k[idx] >= bl.n[idx])
                bl.n[idx] = 0;
            if(adj[idx]) {
                any = true;
                bl.steps += (uint32_t)labs((long)adj[idx]);
                delta[idx] += adj[idx];
            }
        }
#endif
    }
    if(++seg_no == 0)
        seg_no = 1;
    if(!emit(delta, any ? adj : NULL, duration, rate_mm_min, seg_no))
        return false;
    memcpy(out_pos, target, sizeof(out_pos));
    st.segments++;
    st.waits += n == 0;
    c1_streaming = true;

    return true;
}

// A held piece's length: motioncore's (geo[k] goes with core.ring[k], see piece_t).
static inline mc_real g_len (uint32_t k)
{
    return core.ring[k].len;
}

// An arc's radius and start angle, from its start (steps) and centre (mm): the same expressions, in the same
// types, as feeding used when the piece carried them. id: the piece's number since the last reset.
static void arc_of (const piece_t *g, uint32_t id, double *r, double *th0)
{
    if(!arc_c.valid || arc_c.id != id) {
        double x = g->start[g->ax0] / settings.axis[g->ax0].steps_per_mm - g->c0;
        double y = g->start[g->ax1] / settings.axis[g->ax1].steps_per_mm - g->c1;
        arc_c.r = sqrt(x * x + y * y);
        arc_c.th0 = atan2(y, x);
        arc_c.id = id;
        arc_c.valid = true;
    }
    *r = arc_c.r;
    *th0 = arc_c.th0;
}

// A spline's span and the distance into it, from span k at distance d: the spans after it take the rest.
static uint32_t span_find (uint32_t k, double *d)
{
    while(*d > spans[k % MC_SPANS].len && k + 1 < sp_head) {
        *d -= spans[k % MC_SPANS].len;
        k++;
    }
    return k;
}

// X, Y, Z in steps at distance d into spline span k: u from the fraction of its length (mc_bez_u, from the last
// tick's u in the same span), the point relative to its exact start.
static void span_point (uint32_t k, double d, int32_t *target)
{
    k = span_find(k, &d);
    const span_t *sp = &spans[k % MC_SPANS];
    double f = sp->len > 0.0 ? d / sp->len : 1.0;
    f = f < 0.0 ? 0.0 : (f > 1.0 ? 1.0 : f);
    mc_real u = mc_bez_u(&sp->z, (mc_real)f, sp_hint.valid && sp_hint.k == k ? sp_hint.u : 0.0f, NULL);
    mc_real b[3];
    mc_bez_point(&sp->z, u, b);
    sp_hint.valid = true;
    sp_hint.k = k;
    sp_hint.u = u;
    for(uint_fast8_t idx = 0; idx < 3; idx++)
        target[idx] = (int32_t)lround(((double)sp->p0[idx] * 1e-6 + (double)b[idx]) * settings.axis[idx].steps_per_mm);
}

// Every axis in steps at distance d into axis curve k: the cubics' parameter is the distance over the length.
static void axc_point (uint32_t k, double d, int32_t *target)
{
    const span_t *sp = &spans[k % MC_SPANS];
    float u = sp->len > 0.0 ? (float)(d / sp->len) : 1.0f;
    u = u < 0.0f ? 0.0f : (u > 1.0f ? 1.0f : u);
    float w = 1.0f - u, b1 = 3.0f * w * w * u, b2 = 3.0f * w * u * u, b3 = u * u * u;
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        target[idx] = (int32_t)lround(((double)sp->axc.p0[idx] * 1e-6 +
                                       (double)(b1 * sp->axc.d[0][idx] + b2 * sp->axc.d[1][idx] + b3 * sp->axc.d[2][idx])) *
                                      settings.axis[idx].steps_per_mm);
}

// Spans no held piece needs any more: those before the oldest held spline piece's first, or with none held,
// before the spans received since the last spline piece (a piece's spans arrive before it).
static void span_free (void)
{
    uint32_t keep = sp_claimed;
    for(uint32_t i = 0, k = g_tail; i < g_count; i++, k = (k + 1) % MC_RING_CAP)
        if(geo[k].kind == McPiece_Spline || geo[k].kind == McPiece_Axes) {
            keep = geo[k].sp;
            break;
        }
    if(keep > sp_tail && keep <= sp_head)
        sp_tail = keep;
}

// Position in steps at absolute path position s, along the pieces' own geometry.
static void position_at (mc_lpos s, int32_t *target)
{
    uint32_t i = 0, k = g_tail;
    mc_lpos s0 = g_s0;

    while(i + 1 < g_count && s >= s0 + (mc_lpos)g_len(k)) {
        s0 += (mc_lpos)g_len(k);
        i++;
        k = (k + 1) % MC_RING_CAP;
    }

    mc_real len = g_len(k);
    double u = len > 0.0f ? (double)(s - s0) / (double)len : 1.0;
    if(u < 0.0)
        u = 0.0;
    if(u > 1.0)
        u = 1.0;

    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        target[idx] = geo[k].start[idx] + (int32_t)lround((double)geo[k].delta[idx] * u);

    if(geo[k].kind == McPiece_Spline) {  // X, Y, Z along its spans (the others: above)
        const piece_t *g = &geo[k];
        if(u >= 1.0) {
            for(uint_fast8_t idx = 0; idx < 3; idx++)
                target[idx] = g->start[idx] + g->delta[idx];
        } else
            span_point(g->sp, (double)(s - s0) + g->c0, target);
    }

    if(geo[k].kind == McPiece_Axes && u < 1.0)      // S6 (its end: exactly the record's, above)
        axc_point(geo[k].sp, (double)(s - s0), target);

    if(geo[k].kind == McPiece_Arc) {    // the plane's two axes follow the circle (the others: above)
        const piece_t *g = &geo[k];
        if(u >= 1.0) {                   // exactly the end the source gave (no drift through cos/sin)
            target[g->ax0] = g->start[g->ax0] + g->delta[g->ax0];
            target[g->ax1] = g->start[g->ax1] + g->delta[g->ax1];
        } else {
            double r, th0;
            arc_of(g, retired + i, &r, &th0);
            double th = th0 + g->sweep * u;
            target[g->ax0] = (int32_t)lround((g->c0 + r * cos(th)) * settings.axis[g->ax0].steps_per_mm);
            target[g->ax1] = (int32_t)lround((g->c1 + r * sin(th)) * settings.axis[g->ax1].steps_per_mm);
        }
    }
}

// How far corner c lies off the straight segment a -> b: the largest axis component of the perpendicular,
// in steps.
static double off_line (const int32_t *a, const int32_t *b, const int32_t *c)
{
    double ab[N_AXIS], ac[N_AXIS], l2 = 0.0, dot = 0.0, d = 0.0;

    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
        ab[idx] = (double)(b[idx] - a[idx]);
        ac[idx] = (double)(c[idx] - a[idx]);
        l2 += ab[idx] * ab[idx];
        dot += ab[idx] * ac[idx];
    }
    double u = l2 > 0.0 ? dot / l2 : 0.0;
    u = u < 0.0 ? 0.0 : (u > 1.0 ? 1.0 : u);
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        d = fmax(d, fabs(ac[idx] - u * ab[idx]));

    return d;
}

static void tick_once (void)
{
    mc_sample smp;
    mc_lpos s1 = last_s;
    uint32_t replans = core.st.replans;
    int32_t target[N_AXIS];
    float t_used = 0.0f;

    mc_tick(&core, MC_DT, &smp);
    st.ticks++;
    last_s = smp.s;

    if(g_count)
        position_at(smp.s, target);
    else
        memcpy(target, out_pos, sizeof(target));

    // Everything executed: land exactly on the last piece's end (float drift may leave s a hair short).
    if(core.count == 0 && g_count && (smp.state == MC_DONE || smp.state == MC_IDLE)) {
        const piece_t *g = &geo[(g_tail + g_count - 1) % MC_RING_CAP];
        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
            target[idx] = g->start[idx] + g->delta[idx];
    }

    // The path is exact through joins: a tick that crosses a piece end whose corner lies more than half a
    // step off the straight segment is split there, timed by the distance fraction of the tick.
    if(g_count && smp.s > s1) {
        uint32_t i = 0, k = g_tail, splits = 0;
        mc_lpos s0 = g_s0;
        while(i + 1 < g_count && s1 >= s0 + (mc_lpos)g_len(k)) {
            s0 += (mc_lpos)g_len(k);
            i++;
            k = (k + 1) % MC_RING_CAP;
        }
        while(i + 1 < g_count) {
            mc_lpos sb = s0 + (mc_lpos)g_len(k);     // where the next piece starts
            if(sb >= smp.s)
                break;
            uint32_t next = (k + 1) % MC_RING_CAP;
            if(off_line(out_pos, target, geo[next].start) > 0.5) {
                if(splits < MC_MAX_SPLITS) {
                    float tc = MC_DT * (float)((sb - s1) / (smp.s - s1));
                    if(tc > t_used && push_segment(geo[next].start, tc - t_used, smp.v * 60.0f)) {
                        t_used = tc;
                        splits++;
                        st.corners++;
                    }
                } else
                    st.corner_cuts++;
            }
            s0 = sb;
            i++;
            k = next;
        }
    }

    // Synchronised outputs: the pieces the motion has now reached switch theirs on this tick's segment (as grblHAL's
    // planner blocks do, the stepper runs a block's output commands as it starts); messages: their tags to the spool.
    if(out_head != out_tail && smp.s > s1) {
        uint32_t cur = retired;                 // the piece holding smp.s
        mc_lpos e = g_s0;
        for(uint32_t i = 0, k = g_tail; i + 1 < g_count; i++, k = (k + 1) % MC_RING_CAP) {
            e += (mc_lpos)g_len(k);
            if(smp.s <= e)
                break;
            cur++;
        }
#ifdef ST_TIMED_OUTPUTS
        output_command_t *first = NULL, **link = &first;
#endif
        while(out_head != out_tail && (int32_t)(out_q[out_tail % MC_OUT_Q].piece - cur) <= 0) {
            const typeof(out_q[0]) *o = &out_q[out_tail++ % MC_OUT_Q];
            if(o->notify && reach_head - reach_tail < MC_REACH_Q) {
                reach_q[reach_head % MC_REACH_Q].tag = o->tag;
                reach_q[reach_head % MC_REACH_Q].seg = seg_no + 1;     // this tick's segment, made next
                reach_head = reach_head + 1;
            }
#ifdef ST_TIMED_OUTPUTS
            for(uint_fast8_t j = 0; j < o->n; j++) {
#if GRBL_BUILD < 20261107
                output_command_t *cmd = &out_pool[out_pool_i++ % MC_OUT_POOL];
#else
                output_command_t *cmd = malloc(sizeof(output_command_t));   // the core's task frees it
                if(!cmd)
                    continue;
#endif
                cmd->is_digital = true;
                cmd->port = o->port[j];
                cmd->value = o->on[j] ? 1 : 0;
                cmd->next = NULL;
                *link = cmd;
                link = &cmd->next;
            }
#endif
        }
#ifdef ST_TIMED_OUTPUTS
        if(first)
            st_timed_set_outputs(first);
#endif
    }
    push_segment(target, MC_DT - t_used, smp.v * 60.0f);
    if(smp.v > st.v_peak)
        st.v_peak = smp.v;
    trace_tick(target, &smp);

    // x y z steps, then A's and B's (the sim's step log has X, Y, Z only: the rotary checks read them here)
    TLOG("T %lu %a %a %a %a %d %d %u %u %ld %ld %ld %ld %ld\n", (unsigned long)st.ticks, (double)smp.s,
         (double)smp.v, (double)smp.a, (double)smp.j, (int)smp.state, (int)smp.fault,
         (unsigned)core.st.tick_ops_last, (unsigned)(core.st.replans != replans ? core.st.replan_ops_last : 0),
         (long)target[0], (long)target[1], (long)target[2], (long)(N_AXIS > 3 ? target[3] : 0),
         (long)(N_AXIS > 4 ? target[N_AXIS > 4 ? 4 : 0] : 0));

    // Retire what motioncore retired: drop the geometry. The grblHAL side discards the planner blocks (or tells the
    // source) when it sees the count.
    while(retired < pushed - core.count && g_count) {
        g_s0 += (mc_lpos)g_len(g_tail);     // its slot in motioncore's ring is intact until the next push
        g_tail = (g_tail + 1) % MC_RING_CAP;
        g_count--;
        retired++;
    }
    span_free();
}

// Tick while motioncore moves and there is room for a tick's segments (up to 1 + MC_MAX_SPLITS).
static void c1_run (uint_fast8_t room_floor)
{
    while(st_timed_room() > room_floor && (core.state == MC_RUNNING || core.state == MC_PAUSING))
        tick_once();

    if(!(core.state == MC_RUNNING || core.state == MC_PAUSING)) {
        c1_streaming = false;
        streaming = false;
    }
}

// ---- the planner side: commands -------------------------------------------------------------------------------------

// A flush at rest keeps the path position; anything else (a reset while moving) starts the core afresh.
static void c1_reset (const cmd_t *c)
{
    mc_state was = core.state;
    bool flushed = c->flag && mc_flush(&core);

    if(!flushed) {
        mc_lim lim = core.lim;              // mc_init clears the core it is given
        mc_init(&core, &lim, mc_engine_scurve());
    }
    g_tail = g_count = pushed = retired = 0;
    out_head = out_tail = 0;            // synchronised outputs not reached: thrown away with their pieces
    sp_head = sp_tail = sp_claimed = 0;
    sp_hint.valid = false;
    arc_c.valid = false;
    c1_streaming = false;
    mc_set_override(&core, (mc_real)c->value / 100.0f);
    mc_set_override_rapid(&core, (mc_real)c->value2 / 100.0f);
    // ... and where grblHAL says the machine is: at a reset at rest, where the last tick put it (mc_check)
    TLOG("R %lu %d %d %u %u %ld %ld %ld\n", (unsigned long)st.ticks, (int)flushed, (int)was, (unsigned)c->value,
         (unsigned)c->value2, (long)c->pos[0], (long)c->pos[1], (long)c->pos[2]);
    c1_set_limits(&c->lim);
    memcpy(out_pos, c->pos, sizeof(out_pos));
    bl_resync();
    feed_s = last_s = core.s_abs;
}

static void c1_apply (const cmd_t *c)
{
    switch((cmd_kind_t)c->kind) {

        case Cmd_Piece:;
            piece_t *g = &geo[(g_tail + g_count) % MC_RING_CAP];
            *g = c->g;
            if(!mc_push_joined(&core, &c->seg, c->v_join)) {
                st.push_failures++;         // the grblHAL side keeps fewer pieces in flight ththe ring holds
                break;
            }
            if(g_count == 0)                // else it starts where the pieces before it end (feed_s)
                g_s0 = feed_s;
            if(g->kind == McPiece_Axes)
                sp_claimed = sp_head;       // S6: a curve is one piece's: done with once the piece is
            if(g->kind == McPiece_Spline)
                sp_claimed = sp_head - 1u;  // the spans before its last are done with once it is: the next piece may
                                            // start in its last
            mc_lpos s0 = feed_s;            // for the tick log
            feed_s += (mc_lpos)c->seg.len;
            // %a: exact floats, so a PC replay of this log feeds the library bit-identical pieces
            // ... then A's and B's end (0 on a machine without them)
            TLOG("P %lu %a %a %a %a %u %ld %ld %ld %a %a %a %u %ld %ld\n", (unsigned long)pushed, (double)c->seg.len,
                 (double)c->seg.v_ceil, (double)c->seg.v_prog, (double)c->v_join, (unsigned)c->log_id,
                 (long)(g->start[0] + g->delta[0]), (long)(g->start[1] + g->delta[1]),
                 (long)(g->start[2] + g->delta[2]), (double)s0, (double)c->seg.a_max, (double)c->seg.j_max,
                 (unsigned)c->seg.ovr, (long)(N_AXIS > 3 ? g->start[N_AXIS > 3 ? 3 : 0] + g->delta[N_AXIS > 3 ? 3 : 0] : 0),
                 (long)(N_AXIS > 4 ? g->start[N_AXIS > 4 ? 4 : 0] + g->delta[N_AXIS > 4 ? 4 : 0] : 0));
            if((c->flag & 19u) && out_head - out_tail < MC_OUT_Q) {
                uint32_t q = out_head++ % MC_OUT_Q;
                out_q[q].piece = pushed;
                out_q[q].tag = c->log_id;
                out_q[q].notify = !!(c->flag & 16u);
                out_q[q].n = c->flag & 3u;
                out_q[q].port[0] = c->value;
                out_q[q].port[1] = c->value2;
                out_q[q].on[0] = !!(c->flag & 4u);
                out_q[q].on[1] = !!(c->flag & 8u);
            } else if(c->flag & 19u)
                st.push_failures++;
            g_count++;
            pushed++;
            break;

        case Cmd_Pause:
            if(core.state == MC_RUNNING) {
                mc_pause(&core);
                st.holds++;
                TLOG("E %lu pause 0\n", (unsigned long)st.ticks);
            }
            break;

        case Cmd_Resume:
            if(core.state == MC_PAUSED || core.state == MC_PAUSING) {
                mc_resume(&core);
                st.resumes++;
                TLOG("E %lu resume 0\n", (unsigned long)st.ticks);
            }
            break;

        case Cmd_Ovr:
            mc_set_override(&core, (mc_real)c->value / 100.0f);
            st.overrides++;
            TLOG("E %lu ovr %u\n", (unsigned long)st.ticks, (unsigned)c->value);
            break;

        case Cmd_Rovr:
            mc_set_override_rapid(&core, (mc_real)c->value / 100.0f);
            st.overrides++;
            TLOG("E %lu rovr %u\n", (unsigned long)st.ticks, (unsigned)c->value);
            break;

        case Cmd_Sync:
            if(c->flag) {
                memcpy(out_pos, c->pos, sizeof(out_pos));
                bl_resync();
            }
            if(g_count && feed_s != core.s_abs)
                st.s0_breaks++;             // pieces after this would start where the held ones end
            feed_s = last_s = core.s_abs;
            c1_set_limits(&c->lim);
            break;

        case Cmd_Reset:
            c1_reset(c);
            break;

        case Cmd_Span:
            if(sp_head - sp_tail >= MC_SPANS) {
                st.push_failures++;         // the grblHAL side keeps fewer spans in flight ththe ring holds
                break;
            }
            spans[sp_head % MC_SPANS] = c->sp;
            sp_head++;
            break;
    }
}

// ---- the grblHAL side: posting ------------------------------------------------------------------------------------

static void c0_post (const cmd_t *c)
{
    c1_apply(c);
}

static bool c0_room (void)
{
    return in_flight() < MC_RING_CAP;
}

static void c0_post_simple (cmd_kind_t kind, uint8_t value)
{
    cmd_t c;

    memset(&c, 0, sizeof(c));
    c.kind = (uint8_t)kind;
    c.value = value;
    c0_post(&c);
}

// Before the first piece of a motion: the limits from the settings, and the position if the stepper is idle.
static void c0_sync (void)
{
    cmd_t c;

    memset(&c, 0, sizeof(c));
    c.kind = Cmd_Sync;
    c.flag = !st_timed_pending() && !st_is_stepping();
    memcpy(c.pos, sys.position, sizeof(c.pos));
    if(c.flag)
        memcpy(feed_end, sys.position, sizeof(feed_end));
    c.lim = c0_limits();
    c0_post(&c);
}

// ---- the grblHAL side: resets --------------------------------------------------------------------------------------

static void c0_reset (bool keep_position)
{
    cmd_t c;

    memset(&c, 0, sizeof(c));
    c.kind = Cmd_Reset;
    c.flag = keep_position;
    c.epoch = ++epoch;
    last_feed_ovr = sys.override.feed_rate;
    last_rapid_ovr = sys.override.rapid_rate;
    c.value = last_feed_ovr;
    c.value2 = last_rapid_ovr;
    memcpy(c.pos, sys.position, sizeof(c.pos));
    memcpy(feed_end, sys.position, sizeof(feed_end));
    c.lim = c0_limits();
    posted = retired0 = 0;
    sp_posted = outs_posted = 0;
    last_fed = NULL;
    streaming = false;
    latch_pending = false;
    pause_posted = resume_posted = false;
    probe_lead_on = false;
    c0_post(&c);
}

static void mc_planner_reset (void)     // plan_reset(): the queue was discarded (cancel, probe, reset)
{
    st.flushes++;
    c0_reset(true);
}

static void mc_st_reset (void)          // st_reset(): soft reset or abort
{
    st.resets++;
    c0_reset(false);
}

// ---- the grblHAL side: feeding pieces ------------------------------------------------------------------------------

static void c0_post_piece (cmd_t *c, bool *need_sync)
{
    if(*need_sync) {
        c0_sync();
        *need_sync = false;
    }
    c->kind = Cmd_Piece;
    tags[posted % MC_RING_CAP] = c->log_id;
    posted++;
    c0_post(c);
}

// S6: axis curves read in one pass while the machine moves. Reading and checking one takes the A7 about 1.2 ms (5
// axes), and
// a start leaves room for 20 or so once the card brings the next records: one pass would use up most of the stepper's lead
// (~28 ms). At rest there is no limit: the plan starts with all it can hold.
#ifndef MC_AXC_PASS
#define MC_AXC_PASS 4u
#endif

// A spool job's pieces, from its source.
static void c0_feed_source (bool *need_sync)
{
    mc_piece_t p;
    cmd_t c;
    uint_fast8_t curves = c1_moving() ? MC_AXC_PASS : UINT8_MAX;

    while(curves && c0_room() && src->next(&p)) {
        memset(&c, 0, sizeof(c));
        if(p.kind == McPiece_Span) {        // S4: a span's geometry, for the spline pieces after it
            span_t *sp = &c.sp;
            c.kind = Cmd_Span;
            memcpy(sp->p0, p.span.p0, sizeof(sp->p0));
            mc_bez_init(&sp->z, p.span.d[0], p.span.d[1], p.span.d[2]);
            sp->len = p.span.len;
            sp->tag = p.span.tag;
            sp_posted++;
            c0_post(&c);
            continue;
        }
        if(p.kind == McPiece_AxSpan) {      // S6: an axis curve's geometry, for the piece after it
            span_t *sp = &c.sp;
            c.kind = Cmd_Span;
            for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
                sp->axc.p0[idx] = p.axc.p0[idx];
                for(uint_fast8_t i = 0; i < 3; i++)
                    sp->axc.d[i][idx] = (float)p.axc.d[i][idx];
            }
            sp->len = p.axc.len;
            sp->tag = p.axc.tag;
            sp_posted++;
            c0_post(&c);
            continue;
        }
        piece_t *g = &c.g;
        g->kind = (uint8_t)p.kind;
        if(*need_sync) {                    // the stepper idle: the piece starts where the machine is
            c0_sync();
            *need_sync = false;
        }
        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
            g->start[idx] = feed_end[idx];
            g->delta[idx] = p.end[idx] - feed_end[idx];
        }
        if(p.kind == McPiece_Arc) {
            g->ax0 = p.ax0;
            g->ax1 = p.ax1;
            g->c0 = p.c0;
            g->c1 = p.c1;
            g->sweep = p.sweep;
        }
        if(p.kind == McPiece_Spline) {
            g->sp = sp_posted - 1u - p.span_back;
            g->c0 = p.d0;
        }
        if(p.kind == McPiece_Axes) {
            g->sp = sp_posted - 1u;
            curves--;
        }
        c.seg = p.seg;
        c.v_join = p.v_join;
        c.log_id = p.tag;
        if(p.out_n) {                       // synchronised outputs: n, the ports, on/off in bits 2 and 3
            c.flag = (uint8_t)(p.out_n | (p.out_on[0] ? 4u : 0u) | (p.out_on[1] ? 8u : 0u));
            c.value = p.out_port[0];
            c.value2 = p.out_port[1];
        }
        if(p.notify)                        // a message waits for this piece: bit 4
            c.flag |= 16u;
        outs_posted += c.flag != 0;
        memcpy(feed_end, p.end, sizeof(feed_end));
        c0_post_piece(&c, need_sync);
    }
}

// Dense G-code on grblHAL's path:
// every block end is an a = 0 checkpoint, so chord streams run slower than as a spool (the zigzag at 2x: 74.8 s
// against stock's 36.6 s; a fitted spool takes the curves whole). Over each 5 s of feed moves, MC_DENSE_RATE blocks a
// second with a mean under MC_DENSE_MM warns once, until the G-code path has been quiet for 10 s (the next program).
#ifndef MC_DENSE_RATE
#define MC_DENSE_RATE 50u
#endif
#ifndef MC_DENSE_MM
#define MC_DENSE_MM 1.0f
#endif
static struct { uint32_t t0, last, n, warnings; float mm; bool warned; } dense;

static void dense_count (const plan_block_t *b)
{
    uint32_t now = hal.get_elapsed_ticks();

    if(b->condition.rapid_motion || b->condition.jog_motion || sys.probing_state == Probing_Active)
        return;
    if(now - dense.last > 10000u)
        dense.warned = false;
    dense.last = now;
    if(now - dense.t0 >= 5000u) {
        uint32_t ms = now - dense.t0;
        if(!dense.warned && dense.n >= MC_DENSE_RATE * ms / 1000u && dense.mm < MC_DENSE_MM * (float)dense.n) {
            static char text[160];
            dense.warned = true;
            dense.warnings++;
            snprintf(text, sizeof(text), "motioncore: dense G-code (%lu blocks/s, %s mm each on average) runs slower here "
                     "than as a spool: send it through BearCAM", (unsigned long)(dense.n * 1000u / ms),
                     mc_fstr((double)dense.mm / (double)dense.n, 2));
            report_message(text, Message_Warning);
        }
        dense.t0 = now;
        dense.n = 0;
        dense.mm = 0.0f;
    }
    dense.n++;
    dense.mm += b->millimeters;
}

// grblHAL's planner blocks.
static void c0_feed (void)
{
    plan_block_t *head = plan_get_system_motion_block(), *b;
    mc_state s = c1_state();
    bool need_sync = in_flight() == 0 && c1_valid() && (s == MC_IDLE || s == MC_DONE);

    if(src) {
        c0_feed_source(&need_sync);
        return;
    }

    b = last_fed ? last_fed->next : plan_get_current_block();

    while(b && b != head && c0_room()) {

        if(b->spindle.state.synchronized) {     // unreachable with sync compiled out (see the #error above)
            st.refused_sync++;
            break;
        }

        if(need_sync) {                         // feed_end: where the machine is, if the stepper is idle
            c0_sync();
            need_sync = false;
        }

        cmd_t c;
        memset(&c, 0, sizeof(c));
        piece_t *g = &c.g;
        bool abc = false;

        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
            int32_t d = (int32_t)b->steps.value[idx];
            if(b->direction.bits & bit(idx))
                d = -d;
            g->start[idx] = feed_end[idx];
            g->delta[idx] = d;
            feed_end[idx] += d;
            if(idx >= 3 && d)
                abc = true;
        }
        st.abc_pieces += abc;

        mc_seg *seg = &c.seg;
        seg->len = b->millimeters;
        seg->v_ceil = b->rapid_rate / 60.0f;    // the block's axis-limited rate: a physics ceiling
        // Its own limits, from the axes it moves, as grblHAL computes them per block (rotary
        // axes with their own limits, G187's acceleration profile already applied). Jog blocks
        // carry an acceleration only and keep the core's jerk.
        if(b->condition.jerk) {
            seg->a_max = b->max_acceleration / 3600.0f;
            seg->j_max = b->jerk / 216000.0f;
        } else
            seg->a_max = b->acceleration / 3600.0f;
        if(b->condition.rapid_motion) {
            // Rapids: their rate is the programmed speed, scaled by the rapid override at once, queued ones
            // included; the ceiling stays physics.
            seg->v_prog = seg->v_ceil;
            seg->ovr = MC_OVR_RAPID;
        } else {
            seg->v_prog = b->programmed_rate / 60.0f;
            // Blocks grblHAL marks as not feed-overridden (jogs, ...) are not.
            seg->ovr = b->condition.no_feed_override ? MC_OVR_NONE : MC_OVR_FEED;
        }
        // Probe moves: no jerk limiting: a jerk at which the acceleration ramp fits one tick.
        if(sys.probing_state == Probing_Active && seg->a_max > 0.0f)
            seg->j_max = seg->a_max / MC_DT;
        seg->v_exit = 1e30f;                    // known when the next block arrives

        // The planner's junction speed with the block before it (0 if it started from rest).
        c.v_join = sqrtf(b->max_junction_speed_sqr) / 60.0f;
        c.log_id = b->line_number;

        dense_count(b);
        c0_post_piece(&c, &need_sync);
        last_fed = b;
        b = b->next;
    }
}

// ---- the grblHAL side: retiring, segments ---------------------------------------------------------------------------

// Pieces the planner side retired: discard their planner blocks (or tell the source).
static void c0_retire (void)
{
    uint32_t r = c1_retired();

    while(retired0 < r && retired0 < posted) {
        if(src)
            src->retired(tags[retired0 % MC_RING_CAP]);
        else
            plan_discard_current_block();
        retired0++;
    }
    if(retired0 == posted)
        last_fed = NULL;
}

// ---- the back end: called from st_prep_buffer() (the grblHAL side) --------------------------------------------------

static bool mc_prep (void)
{
    sys_state_t state = state_get();

    // Runs dry while moving: the foreground did not keep up (must never happen).
    if(streaming && !st_timed_pending() && c1_moving())
        st.underruns++;

    // A probe latch: the stepper interrupt switches probing off the instant the input triggers. Stop at
    // once rather than when the foreground turns the cancel into a hold; the lead the stepper still runs
    // is MC_PROBE_LEAD ticks.
    bool latched = probing && sys.probing_state != Probing_Active;
    probing = sys.probing_state == Probing_Active;
    // A protected move's contact (the probe watch, mc_spool.c): stopped as a probe latch is.
    static bool contact_seen;
    bool contact = st_backend.contact;
    if(contact && !contact_seen)
        latched = true;
    contact_seen = contact;
    if(latched && c1_state() == MC_RUNNING)
        latch_pending = true;               // held until grblHAL's own hold (or the flush) takes over
    if(sys.step_control.execute_hold)
        latch_pending = false;

    // A posted pause or resume is done once the planner side's state shows it took effect (or that it could not).
    //
    mc_state s = c1_state();
    bool valid = c1_valid();
    if(pause_posted && valid && s != MC_RUNNING)
        pause_posted = false;
    if(resume_posted && valid && !(s == MC_PAUSED || s == MC_PAUSING))
        resume_posted = false;

    // Feed hold, safety door or motion cancel (jog cancel, probe latch): a planned stop.
    if((sys.step_control.execute_hold || latched) && valid && s == MC_RUNNING && !pause_posted) {
        pause_posted = true;
        c0_post_simple(Cmd_Pause, 0);
        s = c1_state();
    }

    // Cycle start after a completed hold.
    if((s == MC_PAUSED || s == MC_PAUSING) && valid && !resume_posted && !sys.step_control.execute_hold &&
        !latch_pending && (state & (STATE_CYCLE|STATE_JOG))) {
        resume_posted = true;
        c0_post_simple(Cmd_Resume, 0);
    }

    // Feed override: slowing down is safe scaling, speeding up replans; both from the true (v, a).
    if(sys.override.feed_rate != last_feed_ovr) {
        last_feed_ovr = sys.override.feed_rate;
        c0_post_simple(Cmd_Ovr, last_feed_ovr);
    }

    // Rapid override: rapid pieces, queued ones included, the same way.
    if(sys.override.rapid_rate != last_rapid_ovr) {
        last_rapid_ovr = sys.override.rapid_rate;
        c0_post_simple(Cmd_Rovr, last_rapid_ovr);
    }

#if MCS_STORE_SD
    uint32_t us0 = mc_spool_sd_us(), pushed0 = pushed;
#endif
    c0_feed();
#if MCS_STORE_SD
    uint32_t us1 = mc_spool_sd_us(), ticks0 = st.ticks, replans0 = core.st.replans;
#endif

    // While a probe move runs, the stepper gets a short lead only: a latch's stop then
    // starts within MC_PROBE_LEAD ticks of the segment running, not a full buffer (~30 ms) later. The short
    // lead holds until the latch's stop is over: a full lead the moment probing ends would let the plan in
    // flight run ahead before the stop is in (with thread-mode replans, a burst on the old plan).
    if(sys.probing_state == Probing_Active || st_backend.watch)     // a probe move, or protected moves (the watch)
        probe_lead_on = true;
    else if(!c1_moving())
        probe_lead_on = false;
    uint_fast8_t room_floor = MC_MAX_SPLITS;
    if(MC_PROBE_LEAD && probe_lead_on)
        room_floor = (SEGMENT_BUFFER_SIZE - 1) - MC_PROBE_LEAD;

    c1_run(room_floor);
#if MCS_STORE_SD
    mc_spool_sd_parts(us1 - us0, pushed - pushed0, mc_spool_sd_us() - us1, st.ticks - ticks0, core.st.replans - replans0);
#endif
    c0_retire();

    // At rest in a hold, every segment handed over: the stepper runs dry and the core completes the hold,
    // as after its own prep.
    if(c1_state() == MC_PAUSED && sys.step_control.execute_hold
      )
    {
            sys.step_control.end_motion = On;
    }

    return true;
}

// ---- $MC: state and counters -------------------------------------------------------------------

static status_code_t mc_command (sys_state_t state, char *line)
{
    if(strcmp(line, "MC"))
        return on_unknown_sys_command ? on_unknown_sys_command(state, line) : Status_Unhandled;

    static const char *names[] = { "IDLE", "RUNNING", "PAUSING", "PAUSED", "DONE" };
    static char buf[560];               // not on the stack (see mc_fstr)

    snprintf(buf, sizeof(buf),
             "[MC:%s|pieces=%u|pushed=%lu|ticks=%lu|segments=%lu|waits=%lu|underruns=%lu|replans=%lu"
             "|replan_ops_max=%lu|tick_ops_max=%lu|holds=%lu|resumes=%lu|overrides=%lu|flushes=%lu|resets=%lu"
             "|corners=%lu|corner_cuts=%lu|fault=%u|sync_refused=%lu|abc_pieces=%lu|v_peak=%s|lim=%s,%s,%s"
             "|state_bytes=%u|ring_cap=%u|geo_bytes=%u|piece_bytes=%u|s0_breaks=%lu|push_failures=%lu]",
             names[core.state], (unsigned)core.count, (unsigned long)pushed, (unsigned long)st.ticks,
             (unsigned long)st.segments, (unsigned long)st.waits, (unsigned long)st.underruns,
             (unsigned long)core.st.replans, (unsigned long)core.st.replan_ops_max,
             (unsigned long)core.st.tick_ops_max, (unsigned long)st.holds, (unsigned long)st.resumes,
             (unsigned long)st.overrides, (unsigned long)st.flushes, (unsigned long)st.resets,
             (unsigned long)st.corners, (unsigned long)st.corner_cuts, (unsigned)core.fault_code, (unsigned long)st.refused_sync, (unsigned long)st.abc_pieces,
             mc_fstr(st.v_peak, 2), mc_fstr(core.lim.v_max, 1), mc_fstr(core.lim.a_max, 1), mc_fstr(core.lim.j_max, 1),
             (unsigned)mc_state_bytes(), (unsigned)MC_RING_CAP, (unsigned)(sizeof(geo) + sizeof(tags)),
             (unsigned)sizeof(piece_t), (unsigned long)st.s0_breaks, (unsigned long)st.push_failures);
    hal.stream.write(buf);
    hal.stream.write(ASCII_EOL);
#ifdef ST_TIMED_ADJ
    snprintf(buf, sizeof(buf), "[MCBL:reversals=%lu|steps=%lu|model=%ld,%ld,%ld|applied=%ld,%ld,%ld]",
             (unsigned long)bl.reversals, (unsigned long)bl.steps, (long)bl.c[0], (long)bl.c[1], (long)bl.c[2],
             (long)st_adjusted[0], (long)st_adjusted[1], (long)st_adjusted[2]);
    hal.stream.write(buf);
    hal.stream.write(ASCII_EOL);
#endif

    return Status_OK;
}

static void mc_report_options (bool newopt)
{
    on_report_options(newopt);
    if(!newopt)
        report_plugin("motioncore planner (spool-motioncore)", "0.1");
}

// ---- the piece source (the spool path), the grblHAL side --------------------------------------------------------------

bool mc_adapter_set_source (const mc_source_t *s)
{
    mc_state cs = c1_state();

    if(in_flight() || !c1_valid() || !(cs == MC_IDLE || cs == MC_DONE) || st_timed_pending())
        return false;
    src = s;
    return true;
}

bool mc_adapter_prime (void)
{
    c0_feed();
    // Protected moves (the probe watch, armed by the spool as it hands over their first piece): the short lead from the
    // first segment, as for a probe move; else a contact at the start would wait for a full lead to run out.
    if(MC_PROBE_LEAD && st_backend.watch)
        probe_lead_on = true;
    uint_fast8_t floor = MC_PROBE_LEAD && probe_lead_on ? (SEGMENT_BUFFER_SIZE - 1) - MC_PROBE_LEAD : 0;
    c1_run(floor ? floor : MC_MAX_SPLITS);
    c0_retire();

    return st_timed_pending();
}

// S4: the start (P0, nm) of a held spline span, by its tag: a hold's rest re-reads that span from the stop point.
bool mc_adapter_span_start (uint32_t tag, int64_t *p0)
{
    for(uint32_t k = sp_tail; k != sp_head; k++)
        if(spans[k % MC_SPANS].tag == tag) {
            memcpy(p0, spans[k % MC_SPANS].p0, 3 * sizeof(int64_t));
            return true;
        }
    return false;
}

bool mc_adapter_axc_start (uint32_t tag, int64_t *p0)
{
    for(uint32_t i = 0, k = g_tail; i < g_count; i++, k = (k + 1) % MC_RING_CAP)
        if(geo[k].kind == McPiece_Axes && spans[geo[k].sp % MC_SPANS].tag == tag) {
            memcpy(p0, spans[geo[k].sp % MC_SPANS].axc.p0, N_AXIS * sizeof(int64_t));
            return true;
        }
    return false;
}

uint32_t mc_adapter_span_room (void)
{
    uint32_t used = sp_posted - c1_sp_freed();

    return used >= MC_SPANS ? 0u : MC_SPANS - used;
}

uint32_t mc_adapter_out_room (void)
{
    uint32_t used = outs_posted - out_tail;

    return used >= MC_OUT_Q ? 0u : MC_OUT_Q - used;
}

mc_state mc_adapter_state (void)
{
    return c1_state();
}

// At rest after a hold (nothing moving, before the reset that throws the queue away): the piece the machine stopped
// in, as position_at() walks the pieces to the last tick's path position: its source tag, how far along it the
// machine is (0..1) and, for an arc, its whole sweep. 1: found; 0: motioncore holds no piece; -1: not yet (the planner side
// has not applied every command the grblHAL side posted: a held job's prep still feeds pieces, and the planner side
// writes geo[],
// g_count and the path position as it applies them; found in testing).
bool mc_adapter_reached (uint32_t *tag)
{
    if(reach_tail == reach_head)
        return false;
    uint32_t ex = st_timed_exec_tag(), seg = reach_q[reach_tail % MC_REACH_Q].seg;
    if(!(ex && (int32_t)(ex - seg) >= 0) && (st_timed_pending() || st_is_stepping()))
        return false;                       // the stepper has not reached that segment yet
    *tag = reach_q[reach_tail % MC_REACH_Q].tag;
    reach_tail = reach_tail + 1;
    return true;
}

int mc_adapter_stopped_in (uint32_t *tag, double *u, double *sweep)
{
    // Still moving as motioncore sees it, but the stepper has run everything it was given and grblHAL is idle or its
    // hold is complete (an underrun ended the cycle): the machine stands at the last tick given, where last_s is.
    if(c1_moving()) {
        sys_state_t state = state_get();
        if(st_timed_pending() || st_is_stepping() ||
           !(state == STATE_IDLE || (state == STATE_HOLD && sys.holding_state == Hold_Complete)))
            return -1;
    }
    if(g_count == 0 || posted == retired0)
        return 0;

    uint32_t i = 0, k = g_tail;
    mc_lpos s0 = g_s0;

    while(i + 1 < g_count && last_s >= s0 + (mc_lpos)g_len(k)) {
        s0 += (mc_lpos)g_len(k);
        i++;
        k = (k + 1) % MC_RING_CAP;
    }

    mc_real len = g_len(k);
    double f = len > 0.0f ? (double)(last_s - s0) / (double)len : 1.0;
    *u = f < 0.0 ? 0.0 : (f > 1.0 ? 1.0 : f);
    *sweep = geo[k].kind == McPiece_Arc ? geo[k].sweep : 0.0;
    *tag = tags[(retired + i) % MC_RING_CAP];
    if(geo[k].kind == McPiece_Spline) {    // S4: the span it stopped in, and how far along that span
        double d = (double)(last_s - s0) + geo[k].c0;
        if(d < 0.0)
            d = 0.0;
        uint32_t m = span_find(geo[k].sp, &d);
        const span_t *sp = &spans[m % MC_SPANS];
        f = sp->len > 0.0 ? d / sp->len : 1.0;
        *u = f < 0.0 ? 0.0 : (f > 1.0 ? 1.0 : f);
        *tag = sp->tag;
    }

    return 1;
}

// Motion motioncore still holds on a spool job, where grblHAL's planner stays empty: a cycle start after a
// completed hold resumes on it (st_timed_ready() in the state machine). On the G-code path the planner's
// blocks do that, so this answers false there and grblHAL decides as before.
static bool mc_more (void)
{
    mc_state s = c1_state();

    return src != NULL && (s == MC_PAUSED || s == MC_PAUSING || s == MC_RUNNING);
}

void mc_adapter_init (void)
{
    mc_lim lim = { 1000.0f, 1000.0f, 10000.0f };    // replaced from the settings before any motion

    mc_init(&core, &lim, mc_engine_scurve());

    st_backend.prep = mc_prep;
    st_backend.planner_reset = mc_planner_reset;
    st_backend.reset = mc_st_reset;
    st_timed_set_more(mc_more);

    on_unknown_sys_command = grbl.on_unknown_sys_command;
    grbl.on_unknown_sys_command = mc_command;

    on_report_options = grbl.on_report_options;
    grbl.on_report_options = mc_report_options;

    mc_spool_init();
}

// The spool path's console module shares this translation unit (the sim's CMake builds one adapter file).
#include "mc_curve.c"       // the library's spline evaluation, built with the adapter as mc_spool.c is
#include "mc_spool.c"
