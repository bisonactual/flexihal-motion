// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/* mc_curve: position by distance along a cubic Bezier span (mc_curve.h). */
#include "mc_curve.h"
#include "mc_internal.h"

/* 5-point Gauss-Legendre on [0, 1]: nodes and weights. Exact for degree 9;
   |B'| is the square root of a quartic, smooth wherever B' is not 0. */
static const mc_real gl_x[5] = {
    0.04691007703066800f, 0.23076534494715845f, 0.5f,
    0.76923465505284155f, 0.95308992296933200f
};
static const mc_real gl_w[5] = {
    0.11846344252809454f, 0.23931433524968324f, 0.28444444444444444f,
    0.23931433524968324f, 0.11846344252809454f
};

/* |B'(u)| (14 + 3 * 7 + 5 weighted ops) */
static mc_real speed(const mc_bez *z, mc_real u)
{
    mc_real d0 = z->a[0] + (2.0f * z->b[0] + 3.0f * z->c[0] * u) * u;
    mc_real d1 = z->a[1] + (2.0f * z->b[1] + 3.0f * z->c[1] * u) * u;
    mc_real d2 = z->a[2] + (2.0f * z->b[2] + 3.0f * z->c[2] * u) * u;
    MC_OPS(26);
    return mc_sqrt(d0 * d0 + d1 * d1 + d2 * d2);
}

/* 5-point Gauss-Legendre of |B'| over [u0, u1] */
static mc_real gl5(const mc_bez *z, mc_real u0, mc_real u1)
{
    mc_real h = u1 - u0, s = 0.0f;
    for (int i = 0; i < 5; i++)
        s += gl_w[i] * speed(z, u0 + gl_x[i] * h);
    MC_OPS(22);
    return s * h;
}

void mc_bez_init(mc_bez *z, const double p1[3], const double p2[3], const double p3[3])
{
    for (int k = 0; k < 3; k++) {
        /* Bernstein -> power basis about P0 (P0 = 0) */
        double a = 3.0 * p1[k];
        double b = 3.0 * p2[k] - 6.0 * p1[k];
        double c = p3[k] - 3.0 * p2[k] + 3.0 * p1[k];
        z->a[k] = (mc_real)a;
        z->b[k] = (mc_real)b;
        z->c[k] = (mc_real)c;
    }
    z->g[0] = 0.0f;
    for (int k = 1; k <= MC_BEZ_SEGS; k++)
        z->g[k] = z->g[k - 1] + gl5(z, (mc_real)(k - 1) / MC_BEZ_SEGS, (mc_real)k / MC_BEZ_SEGS);
}

mc_real mc_bez_len(const mc_bez *z, mc_real u)
{
    int k = (int)(u * (mc_real)MC_BEZ_SEGS);
    if (k > MC_BEZ_SEGS - 1) k = MC_BEZ_SEGS - 1;
    if (k < 0) k = 0;
    mc_real u0 = (mc_real)k / MC_BEZ_SEGS;
    MC_OPS(4);
    return u <= u0 ? z->g[k] : z->g[k] + gl5(z, u0, u);
}

void mc_bez_point(const mc_bez *z, mc_real u, mc_real out[3])
{
    for (int k = 0; k < 3; k++)
        out[k] = ((z->c[k] * u + z->b[k]) * u + z->a[k]) * u;
    MC_OPS(18);
}

void mc_bez_deriv(const mc_bez *z, mc_real u, mc_real out[3])
{
    for (int k = 0; k < 3; k++)
        out[k] = z->a[k] + (2.0f * z->b[k] + 3.0f * z->c[k] * u) * u;
    MC_OPS(21);
}

mc_real mc_bez_u(const mc_bez *z, mc_real frac, mc_real hint, int *iters)
{
    int n = 0;
    if (iters) *iters = 0;
    if (frac <= 0.0f) return 0.0f;
    if (frac >= 1.0f) return 1.0f;
    mc_real target = frac * z->g[MC_BEZ_SEGS];
    mc_real lo = 0.0f, hi = 1.0f;
    mc_real u = hint > 0.0f && hint < 1.0f ? hint : frac;
    MC_OPS(6);
    while (n < MC_BEZ_ITERS) {
        mc_real f = mc_bez_len(z, u) - target;
        if (f < 0.0f) lo = u; else hi = u;
        mc_real sp = speed(z, u);
        if (sp < 1e-12f) sp = 1e-12f;
        mc_real step = mc_div(f, sp);
        n++;
        MC_OPS(8);
        if (mc_abs(step) <= 2e-7f) { /* converged: the float floor */
            u -= step;
            break;
        }
        mc_real un = u - step;
        if (!(un > lo && un < hi)) un = 0.5f * (lo + hi); /* keep to the bracket */
        u = un;
    }
    if (u < 0.0f) u = 0.0f;
    if (u > 1.0f) u = 1.0f;
    if (iters) *iters = n;
    return u;
}
