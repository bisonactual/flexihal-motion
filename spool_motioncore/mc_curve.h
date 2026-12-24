// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/* mc_curve: position by distance along a cubic Bezier span, for spline
 * pieces (spool-motioncore S4).
 *
 * The planner is not involved: a spline reaches motioncore as ordinary
 * constant-ceiling pieces, and the integration maps each tick's path position
 * to a point on the span it lies in. A span is kept relative to its start P0
 * (exact elsewhere, in nanometres), in the power basis, in float32:
 *
 *     B(u) - P0 = ((c u + b) u + a) u,     u in [0, 1]
 *
 * G(u) is the arc length over [0, u] by Gauss-Legendre quadrature of |B'|.
 * A distance d into a span of length l (the pieces' measure, from the PC)
 * is the parameter u with G(u) / G(1) = d / l: normalised, so the span ends
 * exactly at u = 1, and a difference between the PC's arc length and the
 * quadrature is a smooth reparametrisation, not a jump. Nothing accumulates
 * from tick to tick or from span to span.
 *
 * No allocation, no OS calls; <math.h> sqrtf only. Op counts as the core's
 * (mc_internal.h: MC_OPS).
 */
#ifndef MC_CURVE_H
#define MC_CURVE_H

#include "motioncore.h"

#ifdef __cplusplus
extern "C" {
#endif

/* G at the table's points u = k / MC_BEZ_SEGS: each sub-interval by its own
   5-point Gauss-Legendre (once per span); G(u) between them is the table's
   value plus one more 5-point quadrature. Spans with very uneven |B'| (fitted
   FlatPOM spans) need the table: over the whole of [0, u] the quadrature's
   error made a jerk error of 6500 mm/s^3 at 100 mm/s (harness/curve_test). */
#ifndef MC_BEZ_SEGS
#define MC_BEZ_SEGS 4
#endif

typedef struct {
    mc_real a[3], b[3], c[3];  /* B(u) - P0 = ((c u + b) u + a) u, mm       */
    mc_real g[MC_BEZ_SEGS + 1]; /* G(k / MC_BEZ_SEGS); g[MC_BEZ_SEGS] = G(1) */
} mc_bez;

/* A span from its control points' offsets from P0 (mm, double: worked out
   from the record's nanometres), P3 the span's end. The power basis is
   computed in double and rounded once. */
void mc_bez_init(mc_bez *z, const double p1[3], const double p2[3], const double p3[3]);

/* G(u): arc length over [0, u] (u in [0, 1]). */
mc_real mc_bez_len(const mc_bez *z, mc_real u);

/* The parameter at the fraction frac (0..1) of the span's length. hint: a
   parameter near the answer (the last tick's; 0 if none): Newton from there,
   kept inside a bracket, at most MC_BEZ_ITERS steps. *iters (if not NULL)
   gets the steps taken. */
mc_real mc_bez_u(const mc_bez *z, mc_real frac, mc_real hint, int *iters);

/* B(u) - P0 and B'(u), mm and mm per unit u. */
void mc_bez_point(const mc_bez *z, mc_real u, mc_real out[3]);
void mc_bez_deriv(const mc_bez *z, mc_real u, mc_real out[3]);

#ifndef MC_BEZ_ITERS
#define MC_BEZ_ITERS 8
#endif

#ifdef __cplusplus
}
#endif
#endif
