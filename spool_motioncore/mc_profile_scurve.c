// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/* Analytic 7-phase S-curve profile engine .
 *
 * All transitions here start and end with a = 0; the scheduler folds a
 * non-zero current acceleration into a single ramp-to-zero prefix phase, so
 * the engine's closed forms stay 2-case (with/without constant-a hold).
 *
 * Degenerate neither-limit-reached cases are handled with bounded bisection
 * (deterministic iteration count -> analysable WCET): no
 * Newton divergence risk, ops counted.
 */
#include "mc_internal.h"

/* ---- phase builders ------------------------------------------------------ */

static int build_ramp(const mc_lim *lim, mc_real v0, mc_real v1,
                      mc_phase *out, mc_real *ds)
{
    /* jerk-limited velocity transition (v0,0)->(v1,0): up to 3 phases */
    mc_real dv = v1 - v0;
    MC_OPS(2);
    if (mc_abs(dv) < 1e-9f) {
        if (ds) *ds = 0.0f;
        return 0;
    }
    mc_real sgn = dv > 0 ? 1.0f : -1.0f;
    mc_real adv = mc_abs(dv);
    /* peak |a| without hold: sqrt(J*dv); clamp to a_max */
    mc_real apk = mc_sqrt(lim->j_max * adv);
    MC_OPS(2);
    int n = 0;
    mc_real t1, t2;
    if (apk <= lim->a_max) {
        t1 = mc_div(apk, lim->j_max);
        t2 = 0.0f;
    } else {
        apk = lim->a_max;
        t1 = mc_div(apk, lim->j_max);
        /* dv consumed by the two ramps: apk^2/J; hold covers the rest */
        mc_real dv_ramps = mc_div(apk * apk, lim->j_max);
        t2 = mc_div(adv - dv_ramps, apk);
        MC_OPS(2);
    }
    mc_real v = v0, s = 0.0f, a = 0.0f;
    /* phase 1: j = +sgn*J */
    out[n].t = t1; out[n].j = sgn * lim->j_max;
    out[n].a0 = 0.0f; out[n].v0 = v; out[n].s0 = s;
    mc_phase_end(&out[n], &s, &v, &a); n++;
    if (t2 > 0.0f) {
        out[n].t = t2; out[n].j = 0.0f;
        out[n].a0 = a; out[n].v0 = v; out[n].s0 = s;
        mc_phase_end(&out[n], &s, &v, &a); n++;
    }
    out[n].t = t1; out[n].j = -sgn * lim->j_max;
    out[n].a0 = a; out[n].v0 = v; out[n].s0 = s;
    mc_phase_end(&out[n], &s, &v, &a); n++;
    if (ds) *ds = s;
    MC_OPS(6);
    return n;
}

/* distance of a ramp without building phases: symmetric profile =>
 * ds = (v0+v1)/2 * T, T = 2*sqrt(dv/J) or dv/A + A/J */
static mc_real ramp_dist(const mc_lim *lim, mc_real v0, mc_real v1)
{
    mc_real adv = mc_abs(v1 - v0);
    MC_OPS(2);
    if (adv < 1e-9f) return 0.0f;
    mc_real aa = lim->a_max * lim->a_max;
    MC_OPS(1);
    mc_real T;
    if (adv * lim->j_max <= aa) {
        MC_OPS(2);
        T = 2.0f * mc_sqrt(mc_div(adv, lim->j_max));
        MC_OPS(1);
    } else {
        MC_OPS(2);
        T = mc_div(adv, lim->a_max) + mc_div(lim->a_max, lim->j_max);
        MC_OPS(1);
    }
    MC_OPS(3);
    return 0.5f * (v0 + v1) * T;
}

/* ---- vreach: max v1 such that (v1,0)->(v2,0) fits within d --------------- */

static mc_real eng_vreach(const mc_lim *lim, mc_real v2, mc_real d)
{
    if (d <= 0.0f) return v2;
    /* cap the search at v_max (and a bit above v2) */
    mc_real hi = lim->v_max;
    if (ramp_dist(lim, hi, v2) <= d) return hi;
    /* hold-regime closed form: dv >= A^2/J
       (v1+v2)/2 * ((v1-v2)/A + A/J) = d
       => v1^2 + v1*(A^2/J) - (2*A*d + v2^2 - v2*A^2/J) = 0 */
    mc_real aj = mc_div(lim->a_max * lim->a_max, lim->j_max);
    MC_OPS(1);
    {
        mc_real b = aj;
        mc_real cq = 2.0f * lim->a_max * d + v2 * v2 - v2 * aj;
        MC_OPS(6);
        mc_real disc = b * b + 4.0f * cq;
        MC_OPS(3);
        if (disc >= 0.0f) {
            mc_real v1 = 0.5f * (-b + mc_sqrt(disc));
            MC_OPS(3);
            if (v1 - v2 >= aj) {     /* consistent with hold regime */
                MC_OPS(2);
                v1 = mc_min(v1, lim->v_max);
                /* the closed form can land one ulp on the infeasible side
                   of ramp_dist (which every consumer checks against):
                   shave until the SAME predicate accepts it */
                for (int k = 0; k < 8 && ramp_dist(lim, v1, v2) > d; k++) {
                    v1 = v2 + (v1 - v2) * 0.99998f;
                    MC_OPS(3);
                }
                return v1;
            }
            MC_OPS(2);
        }
    }
    /* no-hold regime: bisect v1 in [v2, v2+A^2/J] on ramp_dist(v1,v2)=d */
    mc_real lo = v2, hi2 = v2 + aj;
    MC_OPS(1);
    for (int i = 0; i < 24; i++) {
        mc_real mid = 0.5f * (lo + hi2);
        MC_OPS(2);
        if (ramp_dist(lim, mid, v2) <= d) lo = mid; else hi2 = mid;
        MC_OPS(1);
    }
    return lo;
}

/* ---- vfall: min exit speed decelerating from v0 within d ------------------ */

static mc_real eng_vfall(const mc_lim *lim, mc_real v0, mc_real d)
{
    if (ramp_dist(lim, v0, 0.0f) <= d) return 0.0f;
    mc_real lo = 0.0f, hi = v0;
    for (int i = 0; i < 24; i++) {
        mc_real mid = 0.5f * (lo + hi);
        MC_OPS(2);
        if (ramp_dist(lim, v0, mid) <= d) hi = mid; else lo = mid;
        MC_OPS(1);
    }
    return hi;
}

/* ---- fit: exact-distance profile ----------------------------------------- */

static int eng_fit(const mc_lim *lim, mc_real v0, mc_real v2, mc_real vlim,
                   mc_real d, mc_phase *out)
{
    /* feasibility */
    mc_real dmin = ramp_dist(lim, v0, v2);
    MC_OPS(1);
    if (dmin > d * (1.0f + 1e-4f) + 1e-6f) {
        MC_OPS(3);
        return -1;
    }
    mc_real vpk;
    if (mc_max(v0, v2) <= vlim) {
        /* peak shape: accel - cruise - decel, peak in [max(v0,v2), vlim] */
        vpk = vlim;
        if (ramp_dist(lim, v0, vpk) + ramp_dist(lim, vpk, v2) > d) {
            MC_OPS(1);
            mc_real lo = mc_max(v0, v2), hi = vlim;
            for (int i = 0; i < 24; i++) {
                vpk = 0.5f * (lo + hi);
                MC_OPS(3);
                if (ramp_dist(lim, v0, vpk) + ramp_dist(lim, vpk, v2) <= d)
                    lo = vpk;
                else
                    hi = vpk;
            }
            vpk = lo;
        }
    } else {
        /* one end is above vlim (override-down transient): shed speed as
           fast as the jerk limit allows, cruising at the lowest feasible
           level w in [vlim, max(v0,v2)] */
        vpk = vlim;
        if (ramp_dist(lim, v0, vpk) + ramp_dist(lim, vpk, v2) > d) {
            MC_OPS(1);
            mc_real lo = vlim, hi = mc_max(v0, v2);
            for (int i = 0; i < 24; i++) {
                vpk = 0.5f * (lo + hi);
                MC_OPS(3);
                if (ramp_dist(lim, v0, vpk) + ramp_dist(lim, vpk, v2) <= d)
                    hi = vpk;
                else
                    lo = vpk;
            }
            vpk = hi;
        }
    }
    /* build with ACTUAL phase distances so the piece length is met exactly:
       accel ramp, cruise filler, decel ramp */
    int n = 0;
    mc_real ds_a = 0.0f, ds_d = 0.0f, s = 0.0f;
    mc_phase dec[3];
    n += build_ramp(lim, v0, vpk, out + n, &ds_a);
    int m = build_ramp(lim, vpk, v2, dec, &ds_d);
    s = ds_a;
    mc_real cruise = d - ds_a - ds_d;
    MC_OPS(3);
    if (cruise < 0.0f) cruise = 0.0f;
    if (cruise > 1e-4f && vpk <= 1e-6f) {
        MC_OPS(2);
        return -1; /* cannot cruise at v=0: caller must re-span */
    }
    if (cruise > 1e-9f && vpk > 1e-6f) {
        out[n].t = mc_div(cruise, vpk);
        out[n].j = 0.0f; out[n].a0 = 0.0f; out[n].v0 = vpk; out[n].s0 = s;
        s += cruise;
        MC_OPS(1);
        n++;
    }
    for (int i = 0; i < m; i++) {
        out[n] = dec[i];
        out[n].s0 += s;
        MC_OPS(1);
        n++;
    }
    return n;
}

static int eng_vramp(const mc_lim *lim, mc_real v0, mc_real v1,
                     mc_phase *out, mc_real *ds)
{
    return build_ramp(lim, v0, v1, out, ds);
}

/* ---- general-start transitions (a0 != 0) ---------------------------------
 * (v0,a0) -> (v1,0), time-optimal under |a|<=A, |j|<=J:
 *   v_pred = v0 + a0|a0|/(2J) is the velocity if a is ramped straight to 0
 *   (the minimum-peak continuation).
 *   D = v1 - v_pred decides whether the acceleration excursion goes up or
 *   down from a0; one hold phase at +/-A when the excursion would exceed it.
 */

static int build_ramp_a0(const mc_lim *lim, mc_real v0, mc_real a0,
                         mc_real v1, mc_phase *out, mc_real *ds)
{
    MC_OPS(4);
    if (mc_abs(a0) < 1e-6f)
        return build_ramp(lim, v0, v1, out, ds);
    mc_real J = lim->j_max, A = lim->a_max;
    mc_real v_pred = v0 + mc_div(a0 * mc_abs(a0), 2.0f * J);
    mc_real dv = v1 - v0;
    MC_OPS(7);
    int n = 0;
    mc_real apk, t_hold = 0.0f;
    /* v1 is the speed a0 levels off at, to float32's last bits: one phase. The
       forms below take the peak as the square root of what is left when two
       terms of about a0^2/2 cancel, an excursion made of rounding noise that
       lengthens the settle by up to 2 v sqrt(ulp(v)/J) (27 um at 500 mm/s) */
    if (mc_abs(v1 - v_pred) <= 2.4e-7f * v0) {
        apk = 0.0f;
    } else if (v1 >= v_pred) {
        /* excursion above a0: ramp a0 -> apk (+J), [hold], apk -> 0 (-J) */
        mc_real arg = J * dv + 0.5f * a0 * a0;
        MC_OPS(4);
        apk = arg > 0.0f ? mc_sqrt(arg) : 0.0f;
        if (apk > A) {
            apk = A;
            /* a0 above the limit comes down to it first: both ramps then
               take speed the same way, a0^2/2J in all */
            mc_real dv_ramps = mc_div(a0 > A ? a0 * a0 : 2.0f * A * A - a0 * a0, 2.0f * J);
            t_hold = mc_div(dv - dv_ramps, A);
            MC_OPS(5);
            if (t_hold < 0.0f) t_hold = 0.0f;
        }
    } else {
        /* excursion below a0: ramp a0 -> avl (-J), [hold], avl -> 0 (+J) */
        mc_real arg = 0.5f * a0 * a0 - J * dv;
        MC_OPS(4);
        apk = arg > 0.0f ? -mc_sqrt(arg) : 0.0f;
        if (apk < -A) {
            apk = -A;
            mc_real dv_ramps = -mc_div(a0 < -A ? a0 * a0 : 2.0f * A * A - a0 * a0, 2.0f * J);
            t_hold = mc_div(dv - dv_ramps, -A);
            MC_OPS(5);
            if (t_hold < 0.0f) t_hold = 0.0f;
        }
    }
    mc_real v = v0, s = 0.0f, a = a0;
    mc_real t1 = mc_div(mc_abs(apk - a0), J);
    if (t1 > 0.0f) {
        out[n].t = t1; out[n].j = apk > a0 ? J : -J;
        out[n].a0 = a; out[n].v0 = v; out[n].s0 = s;
        mc_phase_end(&out[n], &s, &v, &a); n++;
    }
    if (t_hold > 0.0f) {
        out[n].t = t_hold; out[n].j = 0.0f;
        out[n].a0 = a; out[n].v0 = v; out[n].s0 = s;
        mc_phase_end(&out[n], &s, &v, &a); n++;
    }
    mc_real t3 = mc_div(mc_abs(apk), J);
    if (t3 > 0.0f) {
        out[n].t = t3; out[n].j = apk > 0.0f ? -J : J;
        out[n].a0 = a; out[n].v0 = v; out[n].s0 = s;
        mc_phase_end(&out[n], &s, &v, &a); n++;
    }
    if (ds) *ds = s;
    MC_OPS(8);
    return n;
}

static mc_real ramp_a0_dist(const mc_lim *lim, mc_real v0, mc_real a0, mc_real v1)
{
    mc_phase tmp[3];
    mc_real ds = 0.0f;
    build_ramp_a0(lim, v0, a0, v1, tmp, &ds);
    return ds;
}

static mc_real eng_vreach_a0(const mc_lim *lim, mc_real v0, mc_real a0, mc_real d)
{
    if (mc_abs(a0) < 1e-6f) return eng_vreach(lim, v0, d);
    mc_real v_pred = v0 + mc_div(a0 * mc_abs(a0), 2.0f * lim->j_max);
    MC_OPS(4);
    if (v_pred < 0.0f) v_pred = 0.0f;
    /* if even settling a to zero does not fit in d, no a=0-ending profile
       exists: report the levelling velocity and let fit's dmin check rule */
    if (ramp_a0_dist(lim, v0, a0, v_pred) > d) return v_pred;
    mc_real hi = lim->v_max;
    if (ramp_a0_dist(lim, v0, a0, hi) <= d) return hi;
    mc_real lo = v_pred; /* reachable in ds >= 0; monotone above v_pred */
    for (int i = 0; i < 24; i++) {
        mc_real mid = 0.5f * (lo + hi);
        MC_OPS(2);
        if (ramp_a0_dist(lim, v0, a0, mid) <= d) lo = mid; else hi = mid;
        MC_OPS(1);
    }
    return lo;
}

static mc_real eng_vfall_a0(const mc_lim *lim, mc_real v0, mc_real a0, mc_real d)
{
    if (mc_abs(a0) < 1e-6f) return eng_vfall(lim, v0, d);
    if (ramp_a0_dist(lim, v0, a0, 0.0f) <= d) return 0.0f;
    mc_real v_pred = v0 + mc_div(a0 * mc_abs(a0), 2.0f * lim->j_max);
    MC_OPS(4);
    if (v_pred < 0.0f) v_pred = 0.0f;
    if (ramp_a0_dist(lim, v0, a0, v_pred) > d) return v_pred; /* see vreach_a0 */
    /* ds(V) may be U-shaped on [0, v_pred]; hi starts feasible, lo starts
       infeasible, so the bisection converges to the feasible set's lower
       edge regardless */
    mc_real lo = 0.0f, hi = v_pred;
    for (int i = 0; i < 24; i++) {
        mc_real mid = 0.5f * (lo + hi);
        MC_OPS(2);
        if (ramp_a0_dist(lim, v0, a0, mid) <= d) hi = mid; else lo = mid;
        MC_OPS(1);
    }
    return hi;
}

static int eng_fit_a0(const mc_lim *lim, mc_real v0, mc_real a0, mc_real v2,
                      mc_real vlim, mc_real d, mc_phase *out)
{
    if (mc_abs(a0) < 1e-6f) return eng_fit(lim, v0, v2, vlim, d, out);
    if (vlim < v2) vlim = v2; /* endpoint above ceiling: transient */
    mc_real dmin = ramp_a0_dist(lim, v0, a0, v2);
    MC_OPS(3);
    if (dmin > d * (1.0f + 1e-4f) + 1e-6f) {
        MC_OPS(3);
        return -1;
    }
    /* cruise level w: direct transition to w, cruise, then ramp w -> v2.
       v0 (and even v2) above vlim is allowed: the profile then brakes to
       the ceiling as fast as the jerk limit permits and cruises there. */
    mc_real w = vlim;
    if (ramp_a0_dist(lim, v0, a0, w) + ramp_dist(lim, w, v2) > d) {
        MC_OPS(1);
        mc_real lo = v2, hi = vlim; /* f(v2) = dmin <= d: feasible at lo */
        for (int i = 0; i < 24; i++) {
            w = 0.5f * (lo + hi);
            MC_OPS(3);
            if (ramp_a0_dist(lim, v0, a0, w) + ramp_dist(lim, w, v2) <= d)
                lo = w;
            else
                hi = w;
        }
        w = lo;
    }
    int n = 0;
    mc_real ds_a = 0.0f, ds_d = 0.0f, s;
    mc_phase dec[3];
    n += build_ramp_a0(lim, v0, a0, w, out + n, &ds_a);
    int m = build_ramp(lim, w, v2, dec, &ds_d);
    s = ds_a;
    mc_real cruise = d - ds_a - ds_d;
    MC_OPS(3);
    if (cruise < 0.0f) cruise = 0.0f;
    if (cruise > 1e-4f && w <= 1e-6f) {
        MC_OPS(2);
        return -1; /* cannot cruise at v=0: caller must re-span */
    }
    if (cruise > 1e-9f && w > 1e-6f) {
        out[n].t = mc_div(cruise, w);
        out[n].j = 0.0f; out[n].a0 = 0.0f; out[n].v0 = w; out[n].s0 = s;
        s += cruise;
        MC_OPS(1);
        n++;
    }
    for (int i = 0; i < m; i++) {
        out[n] = dec[i];
        out[n].s0 += s;
        MC_OPS(1);
        n++;
    }
    return n;
}

static const mc_engine ENG = {
    eng_vramp, eng_vreach, eng_vfall, eng_fit,
    build_ramp_a0, eng_vreach_a0, eng_vfall_a0, eng_fit_a0
};

const mc_engine *mc_engine_scurve(void) { return &ENG; }
