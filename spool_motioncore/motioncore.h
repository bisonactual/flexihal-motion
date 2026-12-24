// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/* motioncore — portable C11 jerk-limited feed scheduler.
 *
 * Constraints honoured by design:
 *   - no allocation after mc_init (all state lives in the caller's mc_core)
 *   - no OS calls, no I/O, no libc beyond <math.h> float functions
 *   - float32 throughout; the single long-position accumulator is isolated
 *     behind mc_lpos so its precision can be chosen by itself
 *
 * Input:  ring buffer of annotated pieces (length, physics ceiling,
 *         programmed feed, exit pinch) — the flattened enriched spool.
 * Output: mc_tick(dt) emits (s, v) samples; a and j are exposed for
 *         verification.
 */
#ifndef MOTIONCORE_H
#define MOTIONCORE_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- precision policy ---------------------------------------------------- */
typedef float mc_real;   /* all kinematics */
typedef double mc_lpos;  /* ONLY the absolute-position accumulator */

/* ---- compile-time sizing (per-unit SRAM budget is 520 KB total) ---------- */
#ifndef MC_RING_CAP
#define MC_RING_CAP 256u          /* spool pieces buffered onboard            */
#endif
#ifndef MC_WIN
#define MC_WIN 64u                /* pieces per planning window               */
#endif
/* Prefix fit: a replan whose window is cut at MC_WIN pieces (more data beyond
   it) is replanned again once fewer than MC_WIN / 2 of its pieces are left, and
   everything planned past that point is thrown away then. With MC_PREFIX_MS > 0
   the forward pass fits spans only until the plan has run MC_PREFIX_MS past the
   point where that replan comes, and ends the plan with a checked stop (the
   max-rate stop under the lowest limits it crosses, inside the window, at or
   under every boundary's cap; else one more span is fitted and the stop tried
   again, up to the whole window). The backward pass still covers the whole
   window, so every speed is as before: the motion is identical as long as the
   replan comes within MC_PREFIX_MS of its point (synchronous: always; deferred:
   when the offer's lead is within it). A later replan, or none, meets the stop:
   the plan always ends at rest inside the data it knows.
   The stop crosses piece boundaries braking (as a pause's stop does), which the
   planner's spans never do, so a replan that comes while the motion is in it
   (a replan later ththe margin) keeps it and replans from rest. Deferred,
   the margin is at least the offer's lead (mc_replan_prepare), so an offer on
   time never finds the motion there.
   A window that reaches the end of the buffered data gets no such replan unless
   more data comes, so (not deferred) its prefix plan keeps where the fit stopped
   and the core fits the rest of that same window at the same point, with the
   backward pass over the rest only: the plan is then the whole fit's, phase for
   phase. Deferred, such windows are fitted whole.
   0: the whole window is fitted (the previous planner, exactly). */
#ifndef MC_PREFIX_MS
#define MC_PREFIX_MS 16
#endif
#ifndef MC_MAX_PHASES
#define MC_MAX_PHASES (MC_WIN * 7u + 8u)
#endif

/* ---- override classes ---------------------------------------------------- */
enum {
    MC_OVR_FEED = 0,  /* v_prog scaled by the feed override (the default)     */
    MC_OVR_RAPID = 1, /* v_prog scaled by the rapid override                  */
    MC_OVR_NONE = 2   /* v_prog never scaled (blocks that forbid overrides)   */
};

/* ---- spool piece ---------------------------------------------------------
 * a_max / j_max: this piece's own tangential limits (a front end that knows
 * the piece's direction passes the limits of the axes it moves, as grblHAL
 * computes them per block). 0 = the core's limits. The core's v_max always
 * applies; a per-piece speed limit belongs in v_ceil. Zero-initialised
 * fields keep the scalar behaviour: { len, v_ceil, v_prog, v_exit } pieces
 * plan exactly as before. */
typedef struct {
    mc_real len;      /* mm, > 0                                              */
    mc_real v_ceil;   /* mm/s physics ceiling (curvature); NOT override-scaled */
    mc_real v_prog;   /* mm/s programmed feed; scaled by its override class   */
    mc_real v_exit;   /* mm/s junction pinch at END of piece (physics)        */
    mc_real a_max;    /* mm/s^2 this piece's acceleration limit; 0 = core's   */
    mc_real j_max;    /* mm/s^3 this piece's jerk limit; 0 = core's           */
    uint8_t ovr;      /* MC_OVR_FEED, MC_OVR_RAPID or MC_OVR_NONE             */
} mc_seg;

/* ---- machine limits ------------------------------------------------------ */
typedef struct {
    mc_real v_max;    /* mm/s   */
    mc_real a_max;    /* mm/s^2 */
    mc_real j_max;    /* mm/s^3 */
} mc_lim;

/* ---- one constant-jerk phase --------------------------------------------- */
typedef struct {
    mc_real t;        /* duration, s          */
    mc_real j;        /* jerk during phase    */
    mc_real a0, v0;   /* state at phase start */
    mc_real s0;       /* plan-relative pos    */
} mc_phase;

/* ---- profile-engine interface (swappable: scurve / ruckig-1d / ...) ------ */
typedef struct {
    /* phases for a velocity transition (v0,0) -> (v1,0), unconstrained
       distance; returns phase count (<=3), *ds = distance covered          */
    int (*vramp)(const mc_lim *lim, mc_real v0, mc_real v1,
                 mc_phase *out, mc_real *ds);
    /* max entry speed v1 >= v2 such that (v1,0) -> (v2,0) fits in d;
       symmetric, so it is also the max exit speed accelerating from v2     */
    mc_real (*vreach)(const mc_lim *lim, mc_real v2, mc_real d);
    /* min exit speed decelerating from (v0,0) over at most d (0 if a full
       stop fits) */
    mc_real (*vfall)(const mc_lim *lim, mc_real v0, mc_real d);
    /* profile (v0,0) -> (v2,0) covering exactly d, peak <= vlim;
       returns phase count (<=7) or -1 if infeasible                        */
    int (*fit)(const mc_lim *lim, mc_real v0, mc_real v2, mc_real vlim,
               mc_real d, mc_phase *out);

    /* general-start variants: the current state may be mid-ramp (a0 != 0).
       These exist so replans (override / pause / resume) never have to pass
       through a = 0 first — zeroing the acceleration mid-brake discards
       braking progress and breaks feasibility (the grblHAL bug class).
       All end at a = 0. v_pred(v0,a0) must be >= 0 (caller guards).        */
    int (*vramp_a0)(const mc_lim *lim, mc_real v0, mc_real a0, mc_real v1,
                    mc_phase *out, mc_real *ds);
    mc_real (*vreach_a0)(const mc_lim *lim, mc_real v0, mc_real a0, mc_real d);
    mc_real (*vfall_a0)(const mc_lim *lim, mc_real v0, mc_real a0, mc_real d);
    int (*fit_a0)(const mc_lim *lim, mc_real v0, mc_real a0, mc_real v2,
                  mc_real vlim, mc_real d, mc_phase *out);
} mc_engine;

const mc_engine *mc_engine_scurve(void);

/* ---- status -------------------------------------------------------------- */
typedef enum {
    MC_IDLE = 0,      /* no plan; waiting for data                            */
    MC_RUNNING,
    MC_PAUSING,       /* decelerating to a hold                               */
    MC_PAUSED,
    MC_DONE           /* all buffered pieces consumed, stopped                */
} mc_state;

typedef struct {
    mc_lpos s;        /* absolute path position, mm                           */
    mc_real v, a, j;  /* current kinematic state                              */
    mc_state state;
    bool fault;       /* planner hit an infeasible fit (should never happen)  */
} mc_sample;

/* ---- instrumentation (cycle proxy) ---------------------------------------
 * Weighted op counts: add/sub/mul/fma/cmp = 1, div = 14, sqrt = 14
 * (Cortex-M33 FPU latencies). */
typedef struct {
    uint32_t tick_ops_last;
    uint32_t tick_ops_max;
    uint64_t tick_ops_total;
    uint32_t ticks;
    uint32_t replan_ops_last;
    uint32_t replan_ops_max;
    uint32_t replans;
    uint32_t replan_pieces_last; /* window size of the last replan            */
    uint64_t replan_ops_total;   /* every replan's ops (a CPU budget's sum)   */
    uint32_t prefix_cuts;        /* replans that fitted a prefix and a stop   */
    uint32_t conts;              /* rests of windows fitted later (to the end) */
    uint32_t kept;               /* replans that kept the plan in flight      */
    uint32_t nphase_max;         /* most phases a plan has held               */
} mc_stats;

/* ---- core ----------------------------------------------------------------
 * Everything the scheduler owns. sizeof(mc_core) is the RAM footprint. */
typedef struct mc_core_s {
    mc_lim lim;
    const mc_engine *eng;

    /* spool ring */
    mc_seg ring[MC_RING_CAP];
    uint32_t head, tail, count;  /* tail = currently executing piece          */
    mc_lpos tail_start;          /* absolute position of the tail piece start */
    mc_lim last_lim;             /* the last retired piece's own limits       */
    bool have_last;              /* (the motion's end, after its last piece)  */

    /* current plan (covers up to MC_WIN pieces from the tail) */
    mc_phase plan[MC_MAX_PHASES];
    uint32_t nphase;
    uint32_t cur_phase;
    mc_real t_in_phase;
    mc_real t_carry;             /* what adding dt to it rounded away         */
    mc_real plan_len;            /* plan-relative total distance              */
    uint32_t plan_pieces;        /* pieces covered by the plan                */
    bool plan_to_end;            /* plan already stops at end of ring data    */
    /* a prefix plan of a window that reaches the end of the data: where its
       fit stopped (MC_PREFIX_MS); the rest is fitted once MC_WIN / 2 of its
       pieces are left */
    bool cont, cont_go;
    uint32_t tail_ph;            /* the prefix's stop starts at this phase    */
    bool again;                  /* the last replan found no plan from there: the
                                    plan in flight runs on, tried again when its
                                    phase ends or after MC_AGAIN ticks        */
    uint8_t again_in;
    uint32_t again_ph;
    mc_real prefix_lead;         /* deferred copy: the offer's lead, s        */
    uint32_t cont_nph;           /* the prefix's phases (the stop follows)    */
    uint32_t cont_slot;          /* ring slot of the piece before the rest    */
    uint32_t cont_n;             /* that piece and the rest, in pieces        */
    mc_real cont_s, cont_V, cont_L; /* plan distance, speed, the rest's first
                                    piece's length (as the fit had it)      */

    /* position bookkeeping. Plans are built in float32, plan-relative; the
       emitted position is not: phase starts are chained in mc_lpos and only
       the displacement within the current phase is float32, so the output
       carries no rounding noise of the plan-relative position (one float32
       ulp at 70 mm is 7.6 um, several steps of a stepper axis). */
    mc_lpos s_base;              /* absolute position of plan origin          */
    mc_lpos s_abs;               /* current absolute position (the output)    */
    mc_lpos ph_base;             /* absolute position where cur_phase starts  */
    mc_real v, a;                /* current state (kept across replans)       */

    mc_real override_;           /* feed override, 0.1 .. 2.0                 */
    mc_real override_rapid;      /* rapid override, 0.1 .. 2.0                */
    mc_state state;
    bool fault;
    uint8_t fault_code;          /* 1 phase overflow, 2 feasibility assert,
                                    3 infeasible fit                          */
    mc_real fault_v0, fault_lim; /* diagnostics for the fault                 */
    mc_real fault_dn, fault_up, fault_af, fault_V;
    uint32_t fault_span, fault_nx;

    mc_stats st;

    /* deferred replanning (mc_set_deferred): the replan in thread context with
       an atomic plan swap. The tick and the event calls only raise a request;
       an offer is the next plan, computed on a copy of the core advanced to
       the start of its swap tick. */
    bool deferred;
    bool replan_req;             /* a replan is wanted                        */
    bool stop_planned;           /* PAUSING: the plan in flight is the stop   */
    uint32_t ticks;              /* ticks run: the offers' clock              */
    uint32_t gen;                /* events so far: an offer from before one is stale */
    const struct mc_core_s *volatile offer_plan; /* the copy holding the offer; NULL: none */
    uint32_t offer_tick;         /* ticks when the swap happens               */
    uint32_t offer_gen;
    uint32_t offer_ops;          /* counted ops it took (replan stats)        */
    uint32_t swaps, swaps_late, swaps_stale, swaps_moved;
    uint32_t pauses_now;         /* pauses whose single stop was planned in the call */
} mc_core;

/* ---- API ------------------------------------------------------------------ */
void mc_init(mc_core *c, const mc_lim *lim, const mc_engine *eng);
bool mc_push(mc_core *c, const mc_seg *seg);      /* false if ring full        */
/* Push a piece that joins the last buffered one at most at v_join (mm/s):
   the junction pinch a streaming front end only knows once the next piece's
   direction is known. Lowers the last buffered piece's v_exit, never raises
   it, and is ignored when nothing is buffered. Safe at any time: while that
   piece is the end of known data every plan stops at its end (plans end at
   v = 0 at the end of the data they know), so no plan in flight has crossed
   that junction. False if the ring is full (nothing changes then). */
bool mc_push_joined(mc_core *c, const mc_seg *seg, mc_real v_join);
/* Discard every buffered piece and the plan, keeping the absolute position.
   Only at rest (IDLE, PAUSED or DONE): the front end's abort after a planned
   stop (probe latch, jog cancel). False, and nothing changes, while moving. */
bool mc_flush(mc_core *c);
uint32_t mc_free_slots(const mc_core *c);
void mc_set_override(mc_core *c, mc_real k);      /* feed, clamped to [0.1, 2.0] */
/* Rapid override for MC_OVR_RAPID pieces, clamped to [0.1, 2.0]. Like the feed
   override it applies at once to every buffered piece of its class (replanned
   from the true state); pieces' physics ceilings are never scaled. */
void mc_set_override_rapid(mc_core *c, mc_real k);
void mc_pause(mc_core *c);
void mc_resume(mc_core *c);
void mc_tick(mc_core *c, mc_real dt, mc_sample *out);
size_t mc_state_bytes(void);                      /* sizeof(mc_core)           */

/* ---- deferred replanning: the replan in thread context with an atomic plan
 * swap. With mc_set_deferred(c, true) no call replans inline: mc_tick (the
 * lazy trigger, a plan run out), mc_push on an idle core and the event calls
 * (overrides, pause, resume) raise a request and keep the plan in flight, which
 * is always safe to continue (I1: it ends at rest at the end of the data it
 * covers). Events bump a generation. Thread code answers a request:
 *
 *   if (mc_replan_wanted(c)) {
 *       mc_offer o;
 *       ...tick held off...                // e.g. the timer masked
 *       mc_replan_copy(c, &shadow);
 *       ...tick on again...
 *       mc_replan_plan(&shadow, lead, dt, &o);
 *       ...charge the work (o.ops)...      // the offer exists only after it
 *       mc_replan_offer(c, &o);
 *   }
 *
 * mc_replan_copy copies the core into shadow (a memcpy: keep the tick off, and
 * the event calls, for it); mc_replan_plan, which never looks at the core
 * itself, advances the copy by `lead` ticks to the start of the swap tick and
 * replans it there. mc_replan_prepare is both, for a caller the tick and the
 * event calls can't interrupt. The tick that starts the
 * swap tick installs the offer when no event came since the copy and the core
 * is where the copy said it would be; an offer that is stale, late (its swap
 * tick has passed when it arrives) or misplaced is dropped and the request
 * stands. shadow must stay untouched until the offer is installed or dropped
 * (mc_replan_wanted false while one is outstanding). A pause whose single
 * stop fits is the exception: it is planned in the call, as replan() would,
 * for a latch or a hold to react at the next tick; only a pause that needs
 * the planner waits for thread code. */
typedef struct {
    const mc_core *plan;    /* the copy holding the next plan */
    uint32_t swap_tick;     /* c->ticks when it is installed */
    uint32_t gen;
    uint32_t ops;           /* counted ops of the copy's ticks and its replan */
} mc_offer;
void mc_set_deferred(mc_core *c, bool on);
bool mc_replan_wanted(const mc_core *c);
void mc_replan_copy(const mc_core *c, mc_core *shadow);
void mc_replan_plan(mc_core *shadow, uint32_t lead, mc_real dt, mc_offer *out);
void mc_replan_prepare(const mc_core *c, mc_core *shadow, uint32_t lead, mc_real dt, mc_offer *out);
void mc_replan_offer(mc_core *c, const mc_offer *o);

#ifdef __cplusplus
}
#endif
#endif
