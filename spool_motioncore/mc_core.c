// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/* Scheduler: windowed backward/forward jerk-limited planning over the spool
 * ring, with override / pause / resume replans from arbitrary (v, a) states.
 *
 * Invariants:
 *  I1  the plan always ends at v = 0 at the end of planned data, so buffer
 *      starvation degrades to a clean stop, never a limit violation;
 *  I2  physics ceilings (curvature, pinches) are enforced by a backward pass
 *      that is NOT override-scaled, so no override value can make the
 *      current state infeasible;
 *  I3  every replan starts with a single ramp-to-zero-acceleration phase, so
 *      profiles are jerk-continuous across replans (grblHAL's mid-ramp bug
 *      class is structurally impossible);
 *  I4  programmed-feed targets (override-scaled) are approached as fast as
 *      the jerk limit allows but may transiently overshoot after an
 *      override-down (quality, not safety); physics limits never overshoot;
 *  I5  a replan replaces the plan in flight only once its first span is known
 *      to work. The plan in flight always does (it obeys every physics bound
 *      and ends at rest inside the data it knew), but with per-piece limits it
 *      can cross a boundary braking, under limits a new first span, which must
 *      level off there, cannot use: then it runs on and the replan is tried
 *      again a little later.
 */
#include <string.h>
#include "mc_internal.h"

#ifdef MC_DEBUG
#include <stdio.h>
#define MC_DBG(...) fprintf(stderr, __VA_ARGS__)
#else
#define MC_DBG(...) ((void)0)
#endif

uint32_t mc_ops = 0;

/* mm: how far a replan's settle (a0 levelled off to 0) may end past the
   boundary where the plan in flight levelled it off. Float32 plan-relative
   positions tens of mm into a plan drift by a few um between the fit that
   built the plan in flight and the settle computed from its state. */
#define MC_DRIFT 5e-3f

/* mm: a boundary overrun taken as float drift, not infeasibility */
#define MC_OVERRUN 0.02f

/* the same for a first span with a plan in flight to fall back on: closer, as
   that plan meets the boundary: mm past it, and speed over its limit there */
#ifndef MC_KEEP_OVERRUN
#define MC_KEEP_OVERRUN 2e-3f
#endif
#ifndef MC_KEEP_VTOL
#define MC_KEEP_VTOL 1e-4f
#endif

/* ticks until a replan that kept the plan in flight is tried again */
#define MC_AGAIN 8u

/* ------------------------------------------------------------------ helpers */

static mc_real ovr_factor(const mc_core *c, const mc_seg *g)
{
    return g->ovr == MC_OVR_RAPID ? c->override_rapid
         : g->ovr == MC_OVR_NONE ? 1.0f : c->override_;
}

static mc_real eff_ceil(const mc_core *c, const mc_seg *g)
{
    /* physics ceiling and override-scaled programmed feed, machine cap */
    MC_OPS(3);
    mc_real v = g->v_ceil < c->lim.v_max ? g->v_ceil : c->lim.v_max;
    mc_real p = g->v_prog * ovr_factor(c, g);
    return v < p ? v : p;
}

/* a piece's own limits: per-piece a/j where given (> 0), else the core's */
static mc_lim seg_lim(const mc_core *c, const mc_seg *g)
{
    mc_lim l = c->lim;
    if (g->a_max > 0.0f) l.a_max = g->a_max;
    if (g->j_max > 0.0f) l.j_max = g->j_max;
    return l;
}

static void lim_min(mc_lim *l, const mc_lim *o)
{
    if (o->a_max < l->a_max) l->a_max = o->a_max;
    if (o->j_max < l->j_max) l->j_max = o->j_max;
}

static mc_real phys_ceil(const mc_core *c, const mc_seg *g)
{
    MC_OPS(1);
    return g->v_ceil < c->lim.v_max ? g->v_ceil : c->lim.v_max;
}

static const mc_seg *ring_at(const mc_core *c, uint32_t i) /* i from tail */
{
    return &c->ring[(c->tail + i) % MC_RING_CAP];
}

/* limits for the motion from the current position on (off = executed
   distance within the tail piece): those of the first piece still ahead. A
   piece just finished (not yet retired) is behind; the state at its end
   already respects it (a = 0 at a checkpoint, or a span under the lower
   limits of both). At the end of the data: the last piece's. */
static mc_lim cur_lim(const mc_core *c, mc_real off)
{
    if (c->count == 0) return c->have_last ? c->last_lim : c->lim;
    mc_real rem = ring_at(c, 0)->len - off;
    uint32_t i = 0;
    while (rem < 1e-6f && i + 1 < c->count) {
        i++;
        rem += ring_at(c, i)->len;
        MC_OPS(2);
    }
    return seg_lim(c, ring_at(c, i));
}

/* the lowest limits over every piece that the next d mm of path touch;
   *mixed: whether those pieces' limits differ at all */
static mc_lim lim_over(const mc_core *c, mc_real off, mc_real d, bool *mixed)
{
    mc_lim l = cur_lim(c, off), hi = l;
    mc_real start = -off; /* piece start, relative to the current position */
    for (uint32_t i = 0; i < c->count && start <= d; i++) {
        const mc_seg *g = ring_at(c, i);
        if (start + g->len > 1e-6f) { /* a piece behind binds nothing */
            mc_lim o = seg_lim(c, g);
            lim_min(&l, &o);
            if (o.a_max > hi.a_max) hi.a_max = o.a_max;
            if (o.j_max > hi.j_max) hi.j_max = o.j_max;
        }
        start += g->len;
        MC_OPS(6);
    }
    *mixed = hi.a_max > l.a_max || hi.j_max > l.j_max;
    return l;
}

/* ------------------------------------------------------------------ replan  */

static void plan_reset(mc_core *c)
{
    c->nphase = 0;
    c->cur_phase = 0;
    c->t_in_phase = 0.0f;
    c->t_carry = 0.0f;
    c->plan_len = 0.0f;
    c->plan_pieces = 0;
    c->plan_to_end = false;
    c->cont = false;
    c->tail_ph = UINT32_MAX;
    c->again = false;
    c->ph_base = c->s_base;
}

static void push_phase(mc_core *c, mc_phase p)
{
    if (c->nphase < MC_MAX_PHASES) {
        c->plan[c->nphase++] = p;
    } else {
        c->fault = true;
        c->fault_code = 1;
    }
}

/* velocity of a built phase chain at path distance x (upper bound used by
 * the span-0 merge rule); phases' s0 are chain-relative */
static mc_real profile_v_at(const mc_phase *ph, int m, mc_real x)
{
    for (int i = 0; i < m; i++) {
        mc_real se, ve, ae;
        mc_phase_end(&ph[i], &se, &ve, &ae);
        MC_OPS(2);
        if (x <= se || i == m - 1) {
            mc_real lo = 0.0f, hi = ph[i].t;
            for (int k = 0; k < 16; k++) {
                mc_real mid = 0.5f * (lo + hi), ss, vv, aa;
                MC_OPS(2);
                mc_phase_eval(&ph[i], mid, &ss, &vv, &aa);
                if (ss < x) lo = mid; else hi = mid;
            }
            mc_real ss, vv, aa;
            mc_phase_eval(&ph[i], hi, &ss, &vv, &aa);
            return vv;
        }
    }
    return 0.0f;
}

/* Does a stop (phases ph[0..m), chain-relative, covering ds) that starts at
   the current position (off into the tail piece) respect every physics bound
   it crosses: each boundary's pinch and both sides' ceilings, and the end of
   the buffered data? With one set of limits for every piece, the max-rate stop
   brakes at least as hard as any plan in flight and always passes; with per-
   piece limits it can brake softer ththe plan did in a piece with higher
   limits ththe stop's, so it is checked. Slack as the planner's own. */
static bool stop_fits(const mc_core *c, mc_real off, const mc_phase *ph, int m,
                      mc_real ds)
{
    mc_real start = -off; /* piece start, relative to the current position */
    for (uint32_t i = 0; i < c->count; i++) {
        const mc_seg *g = ring_at(c, i);
        mc_real end = start + g->len;
        MC_OPS(2);
        if (end >= ds) return true; /* the stop ends inside this piece */
        if (end > 0.0f) {
            mc_real cap = phys_ceil(c, g);
            if (g->v_exit < cap) cap = g->v_exit;
            if (i + 1 < c->count) {
                mc_real cn = phys_ceil(c, ring_at(c, i + 1));
                if (cn < cap) cap = cn;
            }
            mc_real vb = profile_v_at(ph, m, end);
            MC_OPS(4);
            if (vb > cap * (1.0f + 1e-3f) + 1e-2f) return false;
        }
        start = end;
    }
    /* past the end of the buffered data: only float drift is acceptable */
    return ds <= start + 0.02f;
}

/* defensive stop-cut: braking so hard near standstill that even ramping a
 * to zero would cross v < 0 (v_pred < 0). Emit the ramp cut at the v = 0
 * crossing and come to rest there; the tiny residual a at the cut happens
 * at standstill, where it is physically meaningless. */
static void stop_cut(mc_core *c, const mc_lim *lim)
{
    mc_real a = c->a, v = c->v;
    mc_phase p;
    p.t = mc_div(mc_abs(a), lim->j_max);
    p.j = a > 0 ? -lim->j_max : lim->j_max;
    p.a0 = a; p.v0 = v; p.s0 = 0.0f;
    mc_real lo = 0.0f, hi = p.t;
    for (int i = 0; i < 20; i++) {
        mc_real mid = 0.5f * (lo + hi), ss, vv, aa;
        MC_OPS(2);
        mc_phase_eval(&p, mid, &ss, &vv, &aa);
        if (vv > 0.0f) lo = mid; else hi = mid;
    }
    p.t = lo;
    push_phase(c, p);
    mc_real s_end, v_end, a_end;
    mc_phase_end(&p, &s_end, &v_end, &a_end);
    c->plan_len = s_end;
    MC_OPS(8);
}

typedef struct {
    mc_real L[MC_WIN];        /* piece lengths (first one partial)            */
    mc_real cphys[MC_WIN];    /* physics ceiling per piece                    */
    mc_real ceff[MC_WIN];     /* min(physics, override-scaled feed)           */
    mc_real cap[MC_WIN + 1];  /* physics entry cap at each boundary           */
    mc_real capf[MC_WIN + 1]; /* full (override-aware) entry cap              */
    mc_lim lim[MC_WIN];       /* each piece's own limits (span 0: see replan) */
    uint32_t n;
    uint32_t skip;            /* ring pieces before the first, consumed       */
    uint16_t ring[MC_WIN];    /* each piece's ring offset from the tail       */
    bool to_end;              /* window reaches the end of buffered data      */
} mc_window;

/* the window from ring offset r0 (off into that piece), at most nmax pieces */
static void build_window_at(mc_core *c, uint32_t r0, mc_real off, uint32_t nmax,
                            mc_window *w)
{
    uint32_t avail = c->count;
    uint32_t n = 0;
    mc_real prev_phys = 1e30f, prev_eff = 1e30f, prev_exit = 1e30f;
    w->skip = 0;
    for (uint32_t i = r0; i < avail && n < nmax; i++) {
        const mc_seg *g = ring_at(c, i);
        mc_real L = g->len - (i == r0 ? off : 0.0f);
        MC_OPS(2);
        if (L < 1e-6f) { /* piece already consumed; boundary caps only */
            if (n == 0) w->skip++;
            prev_exit = g->v_exit;
            prev_phys = phys_ceil(c, g);
            prev_eff = eff_ceil(c, g);
            continue;
        }
        mc_real cp = phys_ceil(c, g);
        mc_real ce = eff_ceil(c, g);
        w->L[n] = L;
        w->ring[n] = (uint16_t)i;
        w->cphys[n] = cp;
        w->ceff[n] = ce;
        w->lim[n] = seg_lim(c, g);
        /* entry cap at boundary n: both sides + previous piece's exit pinch */
        mc_real bp = prev_phys < cp ? prev_phys : cp;
        if (prev_exit < bp) bp = prev_exit;
        mc_real bf = prev_eff < ce ? prev_eff : ce;
        if (prev_exit < bf) bf = prev_exit;
        w->cap[n] = bp;
        w->capf[n] = bf;
        MC_OPS(6);
        prev_phys = cp; prev_eff = ce; prev_exit = g->v_exit;
        n++;
    }
    w->n = n;
    /* window reaches the end of buffered data iff no non-empty piece is
       left beyond the n we took */
    w->to_end = true;
    {
        uint32_t k = 0;
        for (uint32_t i = r0; i < avail; i++) {
            const mc_seg *g = ring_at(c, i);
            mc_real L = g->len - (i == r0 ? off : 0.0f);
            if (L < 1e-6f) continue;
            if (++k > n) { w->to_end = false; break; }
        }
    }
    /* final boundary: stop at end of window (I1) */
    w->cap[n] = 0.0f;
    w->capf[n] = 0.0f;
}

static void build_window(mc_core *c, mc_real off, mc_window *w)
{
    build_window_at(c, 0u, off, MC_WIN, w);
}

/* A pause's stop: the max-rate jerk-limited stop from the true (v0, a0),
   under the lowest limits of the pieces it crosses (iterated: lower limits
   lengthen the stop, which may then cross more pieces). With one set of limits
   for every piece this is the old single ramp, always within the old feasible
   envelope (see header invariants). With per-piece limits it can brake softer
   ththe plan in flight did, so it must clear every pinch and ceiling it
   crosses; when it cannot (or the current acceleration exceeds a crossed
   piece's limit), it returns false and the planner stops instead, piece by
   piece. Changes nothing (the stop is in ph[0..*m), covering *ds). */
static bool pause_stop(const mc_core *c, mc_real off, mc_lim cl, mc_real v0, mc_real a0,
                       mc_phase *ph, int *m, mc_real *ds)
{
    mc_lim L = cl;
    bool ok = true, mixed = false;
    for (int it = 0; ; it++) {
        if (mc_abs(a0) > L.a_max * (1.0f + 1e-4f) + 1e-3f || it == 8 ||
            (a0 < 0.0f && v0 + mc_div(a0 * mc_abs(a0), 2.0f * L.j_max) < 0.0f)) {
            ok = false; /* the planner stops instead, from here's limits */
            break;
        }
        *m = c->eng->vramp_a0(&L, v0, a0, 0.0f, ph, ds);
        mc_lim L2 = lim_over(c, off, *ds, &mixed);
        MC_OPS(3);
        if (L2.a_max >= L.a_max && L2.j_max >= L.j_max)
            break;
        lim_min(&L, &L2);
    }
    /* accelerating with a lower jerk than here raises the peak speed */
    if (ok && a0 > 0.0f && L.j_max < cl.j_max)
        ok = false;
    if (ok && mixed)
        ok = stop_fits(c, off, ph, *m, *ds);
    return ok;
}

#if MC_PREFIX_MS > 0
/* The stop that ends a prefix: the max-rate stop from (V, 0) at window
   boundary k, under the lowest limits of the pieces it crosses (iterated, as
   pause_stop does: lower limits lengthen it). It must end inside the window
   (the window ends at rest, cap 0, inside the buffered data) and cross every
   later boundary at or under that boundary's full cap (both sides' physics and
   override-scaled ceilings and the pinch); a piece's highest speed is at its
   entry, the stop only slowing. False: the caller fits one more span. */
static bool tail_stop(const mc_core *c, const mc_window *w, uint32_t k, mc_real V,
                      mc_phase *ph, int *m, mc_real *ds)
{
    if (k >= w->n) return false;
    mc_lim L = w->lim[k];
    for (int it = 0; ; it++) {
        if (it == 8) return false;
        *m = c->eng->vramp(&L, V, 0.0f, ph, ds);
        mc_lim L2 = L;
        mc_real x = 0.0f;
        uint32_t q = k;
        for (; q < w->n && x < *ds; q++) {
            lim_min(&L2, &w->lim[q]);
            x += w->L[q];
            MC_OPS(4);
        }
        if (x < *ds) return false; /* past the window's end */
        if (L2.a_max >= L.a_max && L2.j_max >= L.j_max) break;
        L = L2;
    }
    mc_real x = 0.0f;
    for (uint32_t q = k; q + 1 < w->n; q++) {
        x += w->L[q];
        MC_OPS(2);
        if (x >= *ds) break;
        mc_real cap = w->capf[q + 1];
        if (cap < V) {
            mc_real vb = profile_v_at(ph, *m, x);
            MC_OPS(3);
            if (vb > cap * (1.0f + 1e-4f) + 1e-4f) return false;
        }
    }
    return true;
}
#endif

/* rebase plan origin to the current state (before any replan) */
static void rebase(mc_core *c)
{
    c->s_base = c->s_abs;
    c->ph_base = c->s_abs;
}

/* the plan in flight goes, a new one starts from here (I5: only now) */
#define PLAN_OPEN() do { if (!open) { rebase(c); plan_reset(c); open = true; } } while (0)

static void replan(mc_core *c)
{
#ifndef MC_NO_PROFILE
    uint32_t ops0 = mc_ops;
#endif
    /* cont: the rest of a prefix plan's window (see MC_PREFIX_MS): the plan's
       origin and its prefix stay, its stop goes */
    bool cont = c->cont_go;
    c->cont_go = false;
    const uint32_t nph0 = c->nphase, tail0 = c->tail_ph;
    if (cont) {
        c->nphase = c->cont_nph;
        c->cont = false;
        c->tail_ph = UINT32_MAX;
    }
    bool open = cont, kept = false;
    const bool in_flight = !cont && c->cur_phase < c->nphase;
    mc_real v0 = c->v, a0 = c->a;
    if (mc_abs(a0) < 1e-6f) a0 = 0.0f;
    /* off = executed distance within the tail piece */
    mc_real off = (mc_real)((cont ? c->s_base : c->s_abs) - c->tail_start);
    const mc_lim cl = cur_lim(c, off); /* limits where the machine is now */
    mc_real v_pred = v0 + mc_div(a0 * mc_abs(a0), 2.0f * cl.j_max);
    bool stopping = false; /* pause that needs the planner (see below) */
    MC_OPS(6);

    if (!cont && v_pred < -1e-6f) {
        /* braking so hard that even ramping a to zero crosses standstill
           (on a planned stop that is float noise on v_pred): cut to rest;
           when the cut runs out the core replans cleanly from (0,0). The
           true (v, a) stays the current state, and the cut claims the
           buffered pieces so the lazy trigger does not re-cut every tick
           (that reported v = 0 while the axis still moved). */
        PLAN_OPEN();
        stop_cut(c, &cl);
        c->plan_pieces = c->count;
        c->plan_to_end = false;
        goto done;
    }

    if (!cont && c->state == MC_PAUSING) {
        mc_phase ph[3];
        mc_real ds = 0.0f;
        int m = 0;
        if (pause_stop(c, off, cl, v0, a0, ph, &m, &ds)) {
            PLAN_OPEN();
            for (int i = 0; i < m; i++)
                push_phase(c, ph[i]);
            c->plan_len = ds;
            c->plan_to_end = false;
            goto done;
        }
        stopping = true;
    }

    {
        mc_window w;
        if (cont)
            build_window_at(c, (c->cont_slot + MC_RING_CAP - c->tail) % MC_RING_CAP, 0.0f,
                            c->cont_n, &w);
        else
            build_window(c, off, &w);
        if (w.n == 0 && cont) {
            /* nothing left to fit: the prefix and its stop stay as they are */
            c->nphase = nph0;
            c->tail_ph = tail0;
            goto done;
        }
        if (w.n == 0) {
            /* no data left: stop */
            mc_phase ph[3];
            mc_real ds;
            int m = c->eng->vramp_a0(&cl, v0, a0, 0.0f, ph, &ds);
            PLAN_OPEN();
            for (int i = 0; i < m; i++) push_phase(c, ph[i]);
            c->plan_len = ds;
            c->plan_to_end = true;
            goto done;
        }
        /* backward passes: physics feasibility and full targets */
        mc_real allowp[MC_WIN + 1], allowf[MC_WIN + 1];
        allowp[w.n] = 0.0f;
        allowf[w.n] = 0.0f;
        for (int i = (int)w.n - 1; i >= 0; i--) {
            mc_real rp = c->eng->vreach(&w.lim[i], allowp[i + 1], w.L[i]);
            /* a full stop inside the piece honours every bound past it, and
               jerk-limited braking to rest can need less room than braking
               to a nonzero speed (braking distance is not monotone in the
               target): the entry speed of that stop is feasible too. A
               streaming front end that adds a pinch where the data used to
               end must not make the plan in flight, which was stopping
               there, look infeasible. */
            if (allowp[i + 1] > 0.0f) {
                mc_real r0 = c->eng->vreach(&w.lim[i], 0.0f, w.L[i]);
                if (r0 > rp) rp = r0;
                MC_OPS(2);
            }
            mc_real rf = c->eng->vreach(&w.lim[i], allowf[i + 1], w.L[i]);
            allowp[i] = w.cap[i] < rp ? w.cap[i] : rp;
            allowf[i] = w.capf[i] < rf ? w.capf[i] : rf;
            if (allowp[i] < allowf[i]) allowf[i] = allowp[i];
            MC_OPS(4);
        }
        /* a pause the single stop could not take: every target past span 0
           is a stop, so each span brakes as hard as its own limits allow and
           the first one that can stop does (below) */
        if (stopping)
            for (uint32_t i = 1; i <= w.n; i++) allowf[i] = 0.0f;
        /* span 0 starts from the true (v0, a0). A non-zero a0 needs distance
           to settle back to zero, so the first span merges pieces until it
           is at least 1.5x the settling distance; interior ceilings, caps
           and pinches of merged pieces bound its vlim conservatively. */
        uint32_t span0_end = 1; /* pieces merged into span 0 */
        mc_real L0 = w.L[0];
        mc_real vlim0 = w.ceff[0];
        bool merged = false;
        /* span 0's limits: the lowest of the pieces it merges. It never
           merges a piece whose acceleration limit is below |a0| (the settle
           would carry the current acceleration into it): it ends at that
           boundary instead, a checkpoint the plan in flight met (it could
           only have crossed it with a != 0 inside a span already planned
           under that piece's limits, which bound a0). */
        mc_lim Ls = w.lim[0];
        /* set when span 0 is just the settle of a0, ending by float drift past
           the boundary it may not merge across (see the guard below) */
        bool settle_only = false;
        mc_phase scratch[3];
        mc_real settle = 0.0f, vps = 0.0f;
        int msc = 0;
        if (!cont) {
            mc_real need = 0.0f;
            vps = v0 + mc_div(a0 * mc_abs(a0), 2.0f * Ls.j_max);
            mc_real vhot = v0 > vps ? v0 : vps;
            if (a0 != 0.0f) {
                msc = c->eng->vramp_a0(&Ls, v0, a0, vps, scratch, &settle);
                need = settle * 1.5f + 1e-4f;
                MC_OPS(8);
            }
            /* never merge past a boundary whose PHYSICS cap is below the
               velocity the settling profile carries there: while braking
               that is the settle profile's v at the boundary (any valid
               continuation brakes at least as hard); while accelerating it
               is bounded by vhot. Feed-scaled caps inside the merged span
               are a declared override transient, folded into vlim0. */
            while (span0_end < w.n) {
                if (L0 >= need) {
                    /* long enough to settle a0. The span's end is an a = 0
                       checkpoint that must be reachable at v <= allowp. A
                       replan that starts inside the previous plan's merged
                       span (or its cruise) can face a checkpoint that plan
                       crossed with a != 0 and never had to meet; the
                       previous plan is the witness that a continuation
                       fits, so merge on until the checkpoint is reachable
                       (streaming front ends replthere all the time). */
                    mc_real dn0 = c->eng->vfall_a0(&Ls, v0, a0, L0);
                    MC_OPS(3);
                    if (dn0 <= allowp[span0_end] * (1.0f + 1e-3f) + 1e-2f)
                        break;
                    if (w.lim[span0_end].a_max != Ls.a_max ||
                        w.lim[span0_end].j_max != Ls.j_max) {
                        /* the plan in flight may have been stopping right at
                           this boundary (the end of the data it knew): the
                           full stop then measures a hair longer by drift, and
                           braking distance not being monotone, the lowest
                           exit speed jumps. The spans below take that stop as
                           a bounded overrun; merging would plan it under the
                           next piece's other limits instead. */
                        mc_phase st3[3];
                        mc_real dstop = 0.0f;
                        c->eng->vramp_a0(&Ls, v0, a0, 0.0f, st3, &dstop);
                        MC_OPS(3);
                        if (dstop <= L0 + 0.02f)
                            break;
                    }
                } else if (settle <= L0 &&
                           (w.lim[span0_end].a_max != Ls.a_max ||
                            w.lim[span0_end].j_max != Ls.j_max)) {
                    /* the settle fits, only the 1.5x margin is short: do not
                       buy it by merging a piece with other limits. The span
                       would run under the lower of the two: lower ones would
                       lengthen the settle (and, accelerating, raise its
                       peak), higher ones would be given up where the plan in
                       flight braked under them */
                    mc_real dn0 = c->eng->vfall_a0(&Ls, v0, a0, L0);
                    MC_OPS(3);
                    if (dn0 <= allowp[span0_end] * (1.0f + 1e-3f) + 1e-2f)
                        break;
                }
                /* A settle that ends past this boundary by float drift alone
                   (the plan in flight met a = 0 here): when the next piece's
                   limits differ, merging would plan both under the lower,
                   braking softer ththe plan in flight did in one of them.
                   Span 0 is then that settle, and the next span starts where
                   it ends. */
                if ((w.lim[span0_end].a_max != Ls.a_max ||
                     w.lim[span0_end].j_max != Ls.j_max) &&
                    a0 != 0.0f && msc > 0 && settle > L0 &&
                    settle <= L0 + MC_DRIFT && w.L[span0_end] > 2.0f * MC_DRIFT &&
                    vps <= allowp[span0_end] * (1.0f + 1e-3f) + 1e-2f) {
                    settle_only = true;
                    break;
                }
                if (w.lim[span0_end].a_max * (1.0f + 1e-4f) + 1e-3f < mc_abs(a0))
                    break; /* see Ls above (a0 at the limit itself is fine) */
                /* nor a piece whose lower jerk could not level the current
                   braking off before standstill (v_pred < 0: the settle
                   itself would run backwards); the current piece's own
                   limits settle it, the plan in flight being the witness */
                if (a0 < 0.0f && w.lim[span0_end].j_max < Ls.j_max &&
                    v0 + mc_div(a0 * mc_abs(a0), 2.0f * w.lim[span0_end].j_max) < 0.0f)
                    break;
                mc_real carry = (a0 < 0.0f && msc > 0)
                    ? profile_v_at(scratch, msc, L0) : vhot;
                MC_DBG("MERGE? L0=%.6f need=%.6f cap=%.4f carry=%.4f msc=%d settle=%.6f\n",
                       (double)L0, (double)need, (double)w.cap[span0_end],
                       (double)carry, msc, (double)settle);
                /* a (near-)stop boundary is always a checkpoint: a span
                   cannot cruise at v=0 across remaining distance */
                if (w.cap[span0_end] < 0.5f ||
                    w.cap[span0_end] < carry * (1.0f - 1e-4f) - 1e-3f)
                    break;
                MC_OPS(4);
                if (w.capf[span0_end] < vlim0) vlim0 = w.capf[span0_end];
                if (w.ceff[span0_end] < vlim0) vlim0 = w.ceff[span0_end];
                L0 += w.L[span0_end];
                MC_OPS(3);
                if (w.lim[span0_end].a_max < Ls.a_max ||
                    w.lim[span0_end].j_max < Ls.j_max) {
                    /* lower limits: the settle takes longer and carries more */
                    lim_min(&Ls, &w.lim[span0_end]);
                    if (a0 != 0.0f) {
                        vps = v0 + mc_div(a0 * mc_abs(a0), 2.0f * Ls.j_max);
                        if (vps > vhot) vhot = vps;
                        msc = c->eng->vramp_a0(&Ls, v0, a0, vps, scratch, &settle);
                        need = settle * 1.5f + 1e-4f;
                        MC_OPS(8);
                    }
                }
                span0_end++;
                merged = true;
            }
        }
        MC_DBG("REPLAN v0=%.4f a0=%.2f off=%.6f wn=%u L0=%.6f span0_end=%u "
               "merged=%d cap1=%.4f capf1=%.4f allowp1=%.4f allowf1=%.4f\n",
               (double)v0, (double)a0, (double)off, w.n, (double)L0, span0_end,
               (int)merged, (double)w.cap[1], (double)w.capf[1],
               (double)allowp[1], (double)allowf[1]);
        mc_real s = 0.0f;
        mc_real V = v0;
        uint32_t i = 0;
#if MC_PREFIX_MS > 0
        /* a prefix is enough when this window is replanned once fewer than
           MC_WIN / 2 of its pieces are left (it ends short of the data, and
           no pause is planned): at boundary b_trig, counted as the lazy
           trigger counts (consumed pieces before the first included) */
        /* (the plan counts w.n pieces and the trigger retires ring pieces,
           the consumed ones first: it comes once w.n - (MC_WIN/2 - 1) are
           retired, w.skip of them consumed) */
        bool prefix = !cont && !stopping && (!w.to_end || !c->deferred) &&
                      w.n > MC_WIN / 2u - 1u + w.skip;
        uint32_t b_trig = prefix ? w.n - (MC_WIN / 2u - 1u) - w.skip : 0u;
        mc_real T = 0.0f, T_trig = -1.0f;
        uint32_t tq = 0;
        uint32_t pieces_kept = c->plan_pieces;
        if (cont) {
            /* window piece 0 is the one before the rest: start at boundary 1
               as the whole fit stood there */
            s = c->cont_s;
            V = c->cont_V;
            w.L[1] = c->cont_L;
            i = 1;
        }
#endif
        if (settle_only) {
            PLAN_OPEN();
            for (int k = 0; k < msc; k++) push_phase(c, scratch[k]);
            s = settle;
            V = vps;
            w.L[span0_end] -= settle - L0; /* the drift the settle overran */
            c->plan_pieces += span0_end;
            i = span0_end;
            MC_OPS(4);
        }
        while (i < w.n) {
#if MC_PREFIX_MS > 0
            if (prefix && i > 0) {
                while (tq < c->nphase) { T += c->plan[tq++].t; MC_OPS(1); }
                if (i >= b_trig) {
                    if (T_trig < 0.0f) T_trig = T;
                    mc_real margin = 0.001f * (mc_real)MC_PREFIX_MS;
                    if (c->prefix_lead > margin) margin = c->prefix_lead;
                    if (T >= T_trig + margin) {
                        mc_phase st[3];
                        int ms = 0;
                        mc_real dss = 0.0f;
                        if (tail_stop(c, &w, i, V, st, &ms, &dss)) {
                            if (w.to_end) {
                                /* no replan comes unless data does: keep
                                   where the fit stopped for the rest */
                                c->cont = true;
                                c->cont_nph = c->nphase;
                                c->cont_slot = (c->tail + w.ring[i - 1]) % MC_RING_CAP;
                                c->cont_n = w.n - (i - 1);
                                c->cont_s = s;
                                c->cont_V = V;
                                c->cont_L = w.L[i];
                            }
                            c->tail_ph = c->nphase;
                            for (int k = 0; k < ms; k++) { st[k].s0 += s; push_phase(c, st[k]); }
                            s += dss;
                            V = 0.0f;
                            /* the window's pieces, as the whole fit counts
                               them, so the next replan comes where it did */
                            c->plan_pieces = w.n;
#ifndef MC_NO_PROFILE
                            c->st.prefix_cuts++;
#endif
                            break;
                        }
                    }
                }
            }
#endif
            bool first = (i == 0);
            const bool keep = first && in_flight; /* I5 */
            const mc_real over = keep ? MC_KEEP_OVERRUN : MC_OVERRUN;
            const mc_real vtol = keep ? MC_KEEP_VTOL : 1e-3f;
            mc_real A0 = first ? a0 : 0.0f;
            mc_real Li = first ? L0 : w.L[i];
            uint32_t nx = first ? span0_end : i + 1; /* boundary reached */
            mc_real vlim = first ? vlim0 : w.ceff[i];
            const mc_lim *Lp = first ? &Ls : &w.lim[i]; /* this span's limits */
            mc_real up = first ? c->eng->vreach_a0(Lp, V, A0, Li)
                               : c->eng->vreach(Lp, V, Li);
            mc_real Vn = allowf[nx] < up ? allowf[nx] : up;
            if (first && merged && Vn > vlim0) Vn = vlim0; /* interior caps */
            mc_real dn = first ? c->eng->vfall_a0(Lp, V, A0, Li)
                               : c->eng->vfall(Lp, V, Li);
            MC_OPS(3);
            if (Vn < dn && dn > allowp[nx] * (1.0f + vtol) + 10.0f * vtol) {
                /* physics target at the boundary is not reachable within Li
                   (microscopic bookkeeping drift lands on the steep side of
                   the stopping cliff): brake to the target anyway and accept
                   a bounded overrun of the boundary position, instead of
                   carrying excess speed across a pinch */
                mc_real tgt = allowp[nx] < Vn ? allowp[nx] : Vn;
                mc_phase ph2[3];
                mc_real ds = 0.0f;
                int m2 = first
                    ? c->eng->vramp_a0(Lp, V, A0, tgt, ph2, &ds)
                    : c->eng->vramp(Lp, V, tgt, ph2, &ds);
                if (ds - Li > over && tgt > 0.0f) {
                    /* braking distance is not monotone in the target: a
                       full stop can take less distance than braking to
                       tgt. A plan in flight that was stopping at this
                       boundary (the end of the data it knew, before a
                       streaming front end added more) is the witness that
                       the stop fits up to float drift. */
                    mc_phase ph3[3];
                    mc_real ds3 = 0.0f;
                    int m3 = first
                        ? c->eng->vramp_a0(Lp, V, A0, 0.0f, ph3, &ds3)
                        : c->eng->vramp(Lp, V, 0.0f, ph3, &ds3);
                    MC_OPS(2);
                    if (ds3 < ds) {
                        for (int k = 0; k < m3; k++) ph2[k] = ph3[k];
                        m2 = m3;
                        ds = ds3;
                        tgt = 0.0f;
                    }
                }
                mc_real overrun = ds - Li;
                MC_OPS(2);
                if (overrun > over) { /* real infeasibility, not drift */
                    if (keep) { kept = true; break; }
                    c->fault = true;
                    if (c->fault_code == 0) {
                        c->fault_code = 2;
                        c->fault_v0 = dn; c->fault_lim = allowp[nx];
                        c->fault_dn = dn; c->fault_up = up;
                        c->fault_af = allowf[nx]; c->fault_V = V;
                        c->fault_span = i; c->fault_nx = nx;
                    }
                }
                PLAN_OPEN();
                for (int k = 0; k < m2; k++) { ph2[k].s0 += s; push_phase(c, ph2[k]); }
                s += ds;
                V = tgt;
                /* D18 (a): the next span starts past its boundary by the
                   overrun accepted here; take it out of that span, as the
                   settle path does, so the plan's later boundaries stay where
                   the geometry has them (else each sits late by it until a
                   replan re-anchors) */
                if (overrun > 0.0f && nx < w.n && w.L[nx] > overrun + MC_DRIFT) {
                    w.L[nx] -= overrun;
                    MC_OPS(2);
                }
                c->plan_pieces += nx - i;
                i = nx;
                continue;
            }
            if (stopping && dn <= 0.0f) {
                /* pausing, and this span can stop: stop as soon as its
                   limits allow (a fit would brake only at the span's end) */
                mc_phase ph4[3];
                mc_real ds4 = 0.0f;
                int m4 = first ? c->eng->vramp_a0(Lp, V, A0, 0.0f, ph4, &ds4)
                               : c->eng->vramp(Lp, V, 0.0f, ph4, &ds4);
                PLAN_OPEN();
                for (int k = 0; k < m4; k++) { ph4[k].s0 += s; push_phase(c, ph4[k]); }
                s += ds4;
                V = 0.0f;
                c->plan_pieces += nx - i;
                MC_OPS(4);
                break;
            }
            if (Vn < dn) Vn = dn; /* can't shed speed faster (I4) */
            MC_OPS(1);
            /* NB: vlim stays the piece ceiling even when V or Vn exceed it
               (override-down transient): the engines brake to the ceiling
               as fast as the jerk limit allows and cruise there, instead of
               carrying the stale speed across the piece */
            if (Vn > allowp[nx] * (1.0f + vtol) + 10.0f * vtol) {
                /* genuinely cannot brake to the physics limit in time:
                   must not happen (I2) */
                MC_OPS(3);
                if (keep) { kept = true; break; }
                if (!c->fault) {
                c->fault_code = 2;
                c->fault_v0 = Vn;
                c->fault_lim = allowp[nx];
                c->fault_dn = dn; c->fault_up = up;
                c->fault_af = allowf[nx]; c->fault_V = V;
                c->fault_span = i; c->fault_nx = nx;
                }
                c->fault = true;
            }
            mc_phase ph[8];
            int m = first
                ? c->eng->fit_a0(Lp, V, A0, Vn, vlim, Li, ph)
                : c->eng->fit(Lp, V, Vn, vlim, Li, ph);
            if (m < 0)
                MC_DBG("FITFAIL first=%d merged=%d msc=%d settle=%.6f Li=%.6f vps=%.4f Vn=%.4f dn=%.4f allowp=%.4f\n",
                       (int)first, (int)merged, msc, (double)settle, (double)Li, (double)vps,
                       (double)Vn, (double)dn, (double)allowp[nx]);
            if (m < 0 && first && !merged && a0 != 0.0f && msc > 0 &&
                settle >= Li - MC_DRIFT && settle <= Li + MC_DRIFT &&
                (settle <= Li || w.L[nx < w.n ? nx : 0] > 2.0f * MC_DRIFT) &&
                vps <= allowp[nx] * (1.0f + 1e-3f) + 1e-2f) {
                /* the plan in flight levels a0 off exactly at this boundary
                   and the fit misses it by float drift: take the settle
                   itself (its speed may pass the feed target by that drift:
                   quality, not safety, I4), cruising out a shortfall or
                   starting the next span past an overrun */
                PLAN_OPEN();
                for (int k = 0; k < msc; k++) push_phase(c, scratch[k]);
                s = settle;
                if (settle < Li && vps > 0.0f) {
                    mc_phase cr = { mc_div(Li - settle, vps), 0.0f, 0.0f, vps, settle };
                    push_phase(c, cr);
                    s = Li;
                } else if (settle > Li && nx < w.n) {
                    w.L[nx] -= settle - Li;
                }
                V = vps;
                c->plan_pieces += nx - i;
                i = nx;
                MC_OPS(6);
                continue;
            }
            if (m < 0 && dn < Vn) {
                /* ds(target) is not monotone in the target (braking to a
                   higher speed can take MORE distance than stopping): Vn can
                   be unreachable in Li although dn (< Vn) is. Retarget to
                   the largest feasible velocity in the reachable lobe
                   [dn, Vn]; the next spans recover the lost speed. */
                mc_real lo = dn, hi2 = Vn;
                for (int k = 0; k < 20; k++) {
                    mc_real mid = 0.5f * (lo + hi2);
                    MC_OPS(2);
                    mc_phase tmp[3];
                    mc_real dsx = 0.0f;
                    c->eng->vramp_a0(Lp, V, A0, mid, tmp, &dsx);
                    if (dsx <= Li) lo = mid; else hi2 = mid;
                    MC_OPS(1);
                }
                Vn = lo;
                m = c->eng->fit_a0(Lp, V, A0, Vn, vlim, Li, ph);
            }
            if (m < 0) {
                /* infeasible fit: best-effort stop. A stop that overruns the
                   boundary by no more than float drift (the same 0.02 mm the
                   braking branch above accepts) is the bounded-overrun case,
                   not a fault: v = 0 there honours every pinch. */
                mc_real ds;
                m = first ? c->eng->vramp_a0(Lp, V, A0, 0.0f, ph, &ds)
                          : c->eng->vramp(Lp, V, 0.0f, ph, &ds);
                MC_OPS(2);
                if (ds - Li > over) {
                    if (keep) { kept = true; break; }
                    c->fault = true;
                    if (c->fault_code == 0) {
                        c->fault_code = 3;
                        c->fault_v0 = V;
                        c->fault_lim = Vn;
                        c->fault_dn = dn; c->fault_up = up;
                        c->fault_af = allowf[nx]; c->fault_V = Li;
                        c->fault_span = i; c->fault_nx = nx;
                    }
                }
                PLAN_OPEN();
                for (int k = 0; k < m; k++) { ph[k].s0 += s; push_phase(c, ph[k]); }
                s += ds;
                V = 0.0f;
                c->plan_pieces += nx - i;
                break;
            }
            PLAN_OPEN();
            for (int k = 0; k < m; k++) { ph[k].s0 += s; push_phase(c, ph[k]); }
            mc_real s_nom = s + Li;
            if (m > 0 && c->nphase > 0) {
                /* keep s continuous with the actual built geometry */
                mc_real se, ve, ae;
                mc_phase_end(&c->plan[c->nphase - 1], &se, &ve, &ae);
                s = se;
            } else {
                s += Li;
            }
            if (s < s_nom - 1e-3f || s > s_nom + 1e-3f)
                MC_DBG("SPAN_ERR span=%u V=%.4f Vn=%.4f A0=%.2f Li=%.6f "
                       "actual=%.6f nom=%.6f m=%d\n",
                       i, (double)V, (double)Vn, (double)A0, (double)Li,
                       (double)s, (double)s_nom, m);
            V = Vn;
            c->plan_pieces += nx - i;
            i = nx;
            MC_OPS(2);
        }
        if (kept) {
            c->again = true;
            c->again_in = MC_AGAIN;
            c->again_ph = c->cur_phase;
#ifndef MC_NO_PROFILE
            c->st.kept++;
#endif
            goto done;
        }
        c->plan_len = s;
        c->plan_to_end = stopping ? false : w.to_end;
#if MC_PREFIX_MS > 0
        if (c->cont) c->plan_to_end = false; /* it stops before the end until the rest */
        if (cont) {
            c->plan_pieces = pieces_kept; /* as retired since the whole window's */
            c->plan_to_end = true;
        }
#endif
    }
done:
#ifdef MC_DEBUG_PHASES
    for (uint32_t q = 0; q < c->nphase; q++) {
        mc_real se, ve, ae;
        mc_phase_end(&c->plan[q], &se, &ve, &ae);
        MC_DBG("  ph%u t=%.6f j=%.0f a0=%.3f v0=%.5f s0=%.7f -> s=%.7f v=%.5f a=%.3f\n", q,
               (double)c->plan[q].t, (double)c->plan[q].j, (double)c->plan[q].a0,
               (double)c->plan[q].v0, (double)c->plan[q].s0, (double)se, (double)ve, (double)ae);
    }
    MC_DBG("  plan_len=%.7f pieces=%u to_end=%d\n", (double)c->plan_len, c->plan_pieces, (int)c->plan_to_end);
#endif
    if (c->nphase > 0) {
        /* only mc_resume ends a pause */
        if (c->state != MC_PAUSING && c->state != MC_PAUSED) c->state = MC_RUNNING;
    } else {
        c->state = (c->count == 0 && c->state != MC_PAUSED) ? MC_DONE : c->state;
    }
    c->stop_planned = c->state == MC_PAUSING && !kept;
#ifndef MC_NO_PROFILE
    {
        uint32_t d = mc_ops - ops0;
        c->st.replan_ops_last = d;
        if (d > c->st.replan_ops_max) c->st.replan_ops_max = d;
        c->st.replan_ops_total += d;
        if (cont) c->st.conts++; /* not a replan: its ops count with theirs */
        else c->st.replans++;
        c->st.replan_pieces_last = c->plan_pieces;
        if (c->nphase > c->st.nphase_max) c->st.nphase_max = c->nphase;
    }
#endif
}

/* in a prefix's stop (MC_PREFIX_MS): it crosses boundaries braking, under the
   lowest limits it crosses, where a plan's spans have a = 0, so a plan from
   here could need to settle that braking where a lower jerk can't. The stop
   ends at rest inside the data: a replan keeps it, and the core replans from
   rest when it runs out (a pause there pauses at its end). */
static bool in_tail(const mc_core *c)
{
#if MC_PREFIX_MS > 0
    MC_OPS(2);
    return c->tail_ph != UINT32_MAX && c->cur_phase >= c->tail_ph && c->cur_phase < c->nphase;
#else
    (void)c;
    return false;
#endif
}

/* a replan now, or with deferred replanning a request for one; event: the
   reason invalidates offers computed before it */
static void replan_now(mc_core *c, bool event)
{
    if (in_tail(c)) {
        if (event) c->gen++; /* an offer computed before it is stale */
        return;
    }
    if (c->deferred) {
        c->replan_req = true;
        if (event) c->gen++;
        return;
    }
    replan(c);
}

/* the offer, at the start of a tick: installed at its swap tick, kept until
   then, dropped when stale, late or misplaced (the request then stands) */
static void offer_check(mc_core *c)
{
    const mc_core *o = c->offer_plan;
    if (c->offer_gen != c->gen) {
        c->swaps_stale++;
    } else if (c->ticks < c->offer_tick) {
        return;                                 /* its tick is still ahead */
    } else if (c->ticks > c->offer_tick) {
        c->swaps_late++;
    } else if (o->s_abs != c->s_abs || o->tail != c->tail || o->tail_start != c->tail_start ||
               o->v != c->v || o->a != c->a) {
        c->swaps_moved++;                       /* never by design: the copy rthe same ticks */
    } else {
        memcpy(c->plan, o->plan, o->nphase * sizeof(mc_phase));
        c->nphase = o->nphase;
        c->cur_phase = o->cur_phase;
        c->t_in_phase = o->t_in_phase;
        c->t_carry = o->t_carry;
        c->stop_planned = o->stop_planned;
        c->again = o->again;
        c->again_in = o->again_in;
        c->again_ph = o->again_ph;
        c->plan_len = o->plan_len;
        c->plan_pieces = o->plan_pieces;
        c->plan_to_end = o->plan_to_end;
        c->cont = o->cont;
        c->tail_ph = o->tail_ph;
        c->cont_nph = o->cont_nph;
        c->cont_slot = o->cont_slot;
        c->cont_n = o->cont_n;
        c->cont_s = o->cont_s;
        c->cont_V = o->cont_V;
        c->cont_L = o->cont_L;
        c->s_base = o->s_base;
        c->ph_base = o->ph_base;
        /* pieces pushed since the copy: the copy may have found no data */
        c->state = (o->state == MC_DONE && c->count > 0) ? MC_RUNNING : o->state;
        c->fault = o->fault;
        c->fault_code = o->fault_code;
        c->fault_v0 = o->fault_v0; c->fault_lim = o->fault_lim;
        c->fault_dn = o->fault_dn; c->fault_up = o->fault_up;
        c->fault_af = o->fault_af; c->fault_V = o->fault_V;
        c->fault_span = o->fault_span; c->fault_nx = o->fault_nx;
        c->st.replan_ops_last = c->offer_ops;
        if (c->offer_ops > c->st.replan_ops_max) c->st.replan_ops_max = c->offer_ops;
        c->st.replan_ops_total += c->offer_ops;
        c->st.replans++;
        c->st.replan_pieces_last = o->plan_pieces;
        c->swaps++;
        c->offer_plan = NULL;
        c->replan_req = false;
        return;
    }
    c->offer_plan = NULL;
    /* the request stands, unless a pause planned its stop (or came to rest)
       meanwhile: a plan made then would leave the hold */
    c->replan_req = c->state == MC_RUNNING || (c->state == MC_PAUSING && !c->stop_planned);
}

/* ------------------------------------------------------------------ API     */

void mc_init(mc_core *c, const mc_lim *lim, const mc_engine *eng)
{
    memset(c, 0, sizeof(*c));
    c->lim = *lim;
    c->eng = eng;
    c->override_ = 1.0f;
    c->override_rapid = 1.0f;
    c->state = MC_IDLE;
    c->tail_ph = UINT32_MAX;
}

uint32_t mc_free_slots(const mc_core *c) { return MC_RING_CAP - c->count; }

bool mc_push(mc_core *c, const mc_seg *seg)
{
    if (c->count >= MC_RING_CAP || seg->len <= 0.0f) return false;
    c->ring[c->head] = *seg;
    c->head = (c->head + 1) % MC_RING_CAP;
    c->count++;
    if (c->state == MC_IDLE || c->state == MC_DONE) {
        rebase(c);
        /* D18: after DONE the path goes on from the nominal end of the data
           it ran (tail_start, where the retired pieces end): a stop that
           overran its boundary is the new plan's offset into the next piece,
           as during a plan, instead of moving the rest of the path by it.
           From IDLE (a fresh core, a flush) the path starts where it is. */
        if (c->state == MC_IDLE) c->tail_start = c->s_base;
        c->state = MC_RUNNING;
        replan_now(c, true);
    }
    /* while RUNNING, new data is picked up by the lazy replan trigger in
       mc_tick, so bulk pushes cost one replan, not one per piece */
    return true;
}

bool mc_push_joined(mc_core *c, const mc_seg *seg, mc_real v_join)
{
    if (c->count >= MC_RING_CAP || seg->len <= 0.0f) return false;
    if (c->count > 0) {
        mc_seg *last = &c->ring[(c->head + MC_RING_CAP - 1u) % MC_RING_CAP];
        if (v_join < 0.0f) v_join = 0.0f;
        if (v_join < last->v_exit) last->v_exit = v_join;
    }
    return mc_push(c, seg);
}

bool mc_flush(mc_core *c)
{
    if (!(c->state == MC_IDLE || c->state == MC_PAUSED || c->state == MC_DONE))
        return false;
    rebase(c);
    c->head = c->tail = c->count = 0;
    c->tail_start = c->s_base;
    c->have_last = false;
    plan_reset(c);
    c->v = 0.0f;
    c->a = 0.0f;
    c->state = MC_IDLE;
    c->offer_plan = NULL;
    c->replan_req = false;
    c->gen++;
    return true;
}

void mc_set_override(mc_core *c, mc_real k)
{
    if (k < 0.1f) k = 0.1f;
    if (k > 2.0f) k = 2.0f;
    c->override_ = k;
    if (c->state == MC_RUNNING) replan_now(c, true);
}

void mc_set_override_rapid(mc_core *c, mc_real k)
{
    if (k < 0.1f) k = 0.1f;
    if (k > 2.0f) k = 2.0f;
    c->override_rapid = k;
    if (c->state == MC_RUNNING) replan_now(c, true);
}

/* Deferred replanning: a pause whose single stop fits is planned at once, in
   the call, as replan() would plan it now (a few hundred counted ops); only a
   pause that needs the planner waits for thread code. The latch of a probe or a
   feed hold then reacts at the next tick, as without deferral. */
static bool pause_now(mc_core *c)
{
#ifndef MC_NO_PROFILE
    uint32_t ops0 = mc_ops;
#endif
    mc_real v0 = c->v, a0 = c->a;
    if (mc_abs(a0) < 1e-6f) a0 = 0.0f;
    mc_real off = (mc_real)(c->s_abs - c->tail_start);
    const mc_lim cl = cur_lim(c, off);
    mc_real v_pred = v0 + mc_div(a0 * mc_abs(a0), 2.0f * cl.j_max);
    mc_phase ph[3];
    mc_real ds = 0.0f;
    int m = 0;
    MC_OPS(6);
    if (v_pred < -1e-6f || !pause_stop(c, off, cl, v0, a0, ph, &m, &ds))
        return false;
    rebase(c);
    plan_reset(c);
    for (int i = 0; i < m; i++)
        push_phase(c, ph[i]);
    c->plan_len = ds;
    c->plan_to_end = false;
    c->stop_planned = true;
    c->offer_plan = NULL;           /* whatever was coming was for the motion before the pause */
    c->replan_req = false;
    c->gen++;
#ifndef MC_NO_PROFILE
    {
        uint32_t d = mc_ops - ops0;
        c->st.replan_ops_last = d;
        if (d > c->st.replan_ops_max) c->st.replan_ops_max = d;
        c->st.replan_ops_total += d;
        c->st.replans++;
        c->st.replan_pieces_last = c->plan_pieces;
    }
#endif
    c->pauses_now++;
    return true;
}

void mc_pause(mc_core *c)
{
    if (c->state != MC_RUNNING) return;
    c->state = MC_PAUSING;
    c->stop_planned = false;
    if (c->deferred && pause_now(c)) return;
    replan_now(c, true);
}

void mc_resume(mc_core *c)
{
    if (c->state == MC_PAUSED || c->state == MC_PAUSING) {
        c->state = MC_RUNNING;
        c->stop_planned = false;
        replan_now(c, true);
    }
}

void mc_tick(mc_core *c, mc_real dt, mc_sample *out)
{
#ifndef MC_NO_PROFILE
    uint32_t ops0 = mc_ops;
    MC_OPS(12); /* fixed bookkeeping overhead */
#endif
    mc_real j_now = 0.0f;
    if (c->offer_plan) offer_check(c);
    if (c->state == MC_RUNNING || c->state == MC_PAUSING) {
        {
            /* compensated: dt added to a float32 thousands of times loses or
               gains a part of each (a phase of minutes ran 0.7 % fast, one of
               hours never ended) */
            mc_real y = dt - c->t_carry, t = c->t_in_phase + y;
            c->t_carry = (t - c->t_in_phase) - y;
            c->t_in_phase = t;
        }
        MC_OPS(4);
        while (c->cur_phase < c->nphase &&
               c->t_in_phase >= c->plan[c->cur_phase].t) {
            const mc_phase *q = &c->plan[c->cur_phase];
            c->ph_base += (mc_lpos)mc_phase_disp(q, q->t);
            c->t_in_phase -= q->t;
            c->cur_phase++;
            MC_OPS(3);
        }
        if (c->cur_phase >= c->nphase) {
            /* plan exhausted: the chained end of its phases */
            c->s_abs = c->ph_base;
            c->v = 0.0f;
            c->a = 0.0f;
            c->t_in_phase = 0.0f;
            c->t_carry = 0.0f;
            if (c->state == MC_PAUSING) {
                c->state = MC_PAUSED;
            } else if (c->plan_to_end) {
                /* the plan executed to the end of the data it covered:
                   retire those pieces even when float drift left s_abs a
                   hair short of their nominal end (else the last piece
                   never retires and the core idles in RUNNING forever) */
                while (c->plan_pieces > 0 && c->count > 0) {
                    c->last_lim = seg_lim(c, &c->ring[c->tail]);
                    c->have_last = true;
                    c->tail_start += (mc_lpos)c->ring[c->tail].len;
                    c->tail = (c->tail + 1) % MC_RING_CAP;
                    c->count--;
                    c->plan_pieces--;
                }
            } else {
                replan_now(c, false);
            }
        } else {
            const mc_phase *p = &c->plan[c->cur_phase];
            mc_real t = c->t_in_phase;
            mc_real a = p->a0 + p->j * t;
            mc_real v = p->v0 + (p->a0 + 0.5f * p->j * t) * t;
            c->s_abs = c->ph_base + (mc_lpos)mc_phase_disp(p, t);
            c->v = v < 0.0f ? 0.0f : v;
            c->a = a;
            j_now = p->j;
            MC_OPS(8);
        }
        /* retire fully executed pieces */
        {
            mc_lpos s_abs = c->s_abs;
            while (c->count > 0) {
                const mc_seg *g = &c->ring[c->tail];
                if (s_abs + 1e-4 < c->tail_start + (mc_lpos)g->len) break;
                c->last_lim = seg_lim(c, g);
                c->have_last = true;
                c->tail_start += (mc_lpos)g->len;
                c->tail = (c->tail + 1) % MC_RING_CAP;
                c->count--;
                if (c->plan_pieces > 0) c->plan_pieces--;
            }
            if (c->count == 0 && c->cur_phase >= c->nphase &&
                c->state == MC_RUNNING) {
                c->state = MC_DONE;
            }
        }
        /* lazy replan: the plan is running out of pieces but the ring holds
           more data than it covers (either the window was capped, or new
           pieces arrived since) */
        if (c->again && (c->state == MC_RUNNING || c->state == MC_PAUSING)) {
            /* I5: a replan is owed */
            if (c->cur_phase != c->again_ph || --c->again_in == 0) {
                c->again_ph = c->cur_phase;
                c->again_in = MC_AGAIN;
                replan_now(c, false);
            }
        } else if (c->state == MC_RUNNING &&
            c->count > c->plan_pieces &&
            c->plan_pieces < MC_WIN / 2u) {
            replan_now(c, false);
        }
#if MC_PREFIX_MS > 0
        /* a prefix plan of a window that reaches the end of the data, where
           no replan came (no data did): fit the rest of it, as the whole fit
           had it, before the motion gets to its stop. Deferred (the core was
           switched after the plan), or past the prefix, a replan instead. */
        else if (c->cont && c->state == MC_RUNNING && c->plan_pieces < MC_WIN / 2u) {
            if (c->deferred || c->cur_phase >= c->cont_nph) {
                replan_now(c, false);
            } else {
                c->cont_go = true;
                replan(c);
            }
        }
#endif
    }
    out->s = c->s_abs;
    out->v = c->v;
    out->a = c->a;
    out->j = j_now;
    out->state = c->state;
    out->fault = c->fault;
#ifndef MC_NO_PROFILE
    {
        uint32_t d = mc_ops - ops0;
        c->st.tick_ops_last = d;
        if (d > c->st.tick_ops_max) c->st.tick_ops_max = d;
        c->st.tick_ops_total += d;
        c->st.ticks++;
    }
#endif
    c->ticks++;
}

size_t mc_state_bytes(void) { return sizeof(mc_core); }

void mc_set_deferred(mc_core *c, bool on)
{
    c->deferred = on;
    c->offer_plan = NULL;
    c->replan_req = false;
}

bool mc_replan_wanted(const mc_core *c)
{
    return c->deferred && c->replan_req && !c->offer_plan;
}

void mc_replan_copy(const mc_core *c, mc_core *shadow)
{
    memcpy(shadow, c, sizeof(*shadow));
}

void mc_replan_plan(mc_core *shadow, uint32_t lead, mc_real dt, mc_offer *out)
{
    uint32_t ops0 = mc_ops;
    mc_sample smp;

    /* as of the copy: ticks and events since then belong to the core */
    out->swap_tick = shadow->ticks + lead;
    out->gen = shadow->gen;
    shadow->offer_plan = NULL;
    shadow->replan_req = false;
    /* the plan made here runs until the next offer swaps in, a lead later:
       its prefix covers that (plus the trigger's tick and one more) */
    shadow->prefix_lead = (mc_real)(lead + 2u) * dt;
    /* the copy runs the ticks the core will run before the swap tick */
    for (uint32_t k = 0; k < lead; k++)
        mc_tick(shadow, dt, &smp);
    shadow->offer_plan = NULL;
    /* in a prefix's stop the offer is that stop, as the core keeps it; at rest
       in a pause there is nothing to plan until mc_resume */
    if (!in_tail(shadow) && shadow->state != MC_PAUSED) {
        replan(shadow);
    }
    out->plan = shadow;
    out->ops = mc_ops - ops0;
}

void mc_replan_prepare(const mc_core *c, mc_core *shadow, uint32_t lead, mc_real dt, mc_offer *out)
{
    mc_replan_copy(c, shadow);
    mc_replan_plan(shadow, lead, dt, out);
}

void mc_replan_offer(mc_core *c, const mc_offer *o)
{
    c->offer_tick = o->swap_tick;
    c->offer_gen = o->gen;
    c->offer_ops = o->ops;
    c->offer_plan = o->plan;    /* last: the tick sees a complete offer */
}
