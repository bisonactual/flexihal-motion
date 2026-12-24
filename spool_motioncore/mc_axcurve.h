// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_axcurve.h - axis curves on the FIX64 spool: tool-tip control

  THE ONE PLACE FOR THIS LAYOUT. The console's reader (mc_spool.c), its follower (mc_adapter.c), BearCAM's writer (C++,
  sender/spool) and the job's time (mc_time_lib) all include this file and use its functions; none has the layout's
  offsets, units or limit rules of its own. Changing the layout: change it here and raise MCS_AXC_LAYOUT. A console says
  which layouts it takes ($MCS, |axcurve=), the writer writes only those, and a spool says which it is (aux 6), so a
  mismatch is refused in words, never misread.

  Header only, C99 and C++, no grblHAL. Part of spool-motioncore (GPLv3).

  A PIECE IS THREE RECORDS (192 bytes)
    1. kind 16 (McsKind_AxCurve): X, Y, Z as the spline record's fields: end[3] int64 nm; c1[3], c2[3] int32 nm from the
       piece's start. n_cont 2. flags: the override class, MCS_FLAG_GOES_ON.
    2. continuation aux 5 (MCS_CONT_AXROT): A, B, C the same way: end[3] int64 in millionths of a degree (degrees x 1e6, as
       mm x 1e6 is nm); c1[3], c2[3] int32 in hundred-millionths from the start (+-21.47 degrees).
    3. continuation aux 3 (MCS_CONT_SPLINE), one piece: its length, ceiling, acceleration, jerk; v_prog, v_exit.
  Every axis is a cubic Bezier in u = distance / length. The distance is the tool tip's path on the part (where the tip
  stands still, the writer's own measure): the console needs no search and no kinematics.

  THE HEADER'S CONTINUATION, aux 6 (MCS_CONT_MACHINE): the layout, the machine the curves were made for, and its zero.
*/

#ifndef _MC_AXCURVE_H_
#define _MC_AXCURVE_H_

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "spool_fmt.h"

#define MCS_AXC_LAYOUT 1u           // this layout's version
#define MCS_AXC_LAYOUTS "1"         // the layouts this code reads, as $MCS reports them
#define MCS_AXC_AXES 6              // X Y Z, then A B C (grblHAL's axes 3, 4, 5)
#define MCS_AXC_RECORDS 3           // records a piece
#define MCS_AXC_LIN_MM 1e-6         // mm in a linear control point's unit
#define MCS_AXC_ROT_DEG 1e-8        // degrees in a rotary control point's unit
#define MCS_AXC_TICK 0.001          // s: the time a step of an axis's speed at a join is judged over
#define MCS_AXC_STEP 1.2            // the most an axis's speed may step there, in its acceleration over that time
#define MCS_AXC_SUBS 4              // parts of a piece the limits are bounded over
#define MCS_AXC_MIN_LEN 0.001       // mm: a shorter piece isn't written (its ends round to the same place)

// The machine's limits per axis: mm/s, mm/s^2, mm/s^3, and degrees for the rotary ones. n: the axes it has (3 to 6).
typedef struct {
    int n;
    double v[MCS_AXC_AXES], a[MCS_AXC_AXES], j[MCS_AXC_AXES];
} mcs_axc_lim_t;

// One piece as numbers: where it starts and ends (nm, millionths of a degree), its Bezier points from its start (mm,
// degrees; d[2]
// is the end), its length.
typedef struct {
    int64_t p0[MCS_AXC_AXES], end[MCS_AXC_AXES];
    double d[3][MCS_AXC_AXES];
    double len;
    float v_ceil, a_max, j_max, v_prog, v_exit;
} mcs_axc_t;

// ---- the records -----------------------------------------------------------------------------------------------------

// The piece in the three records (their seq and crc are the caller's to set and to have checked), starting at p0.
// shift_z: nm added to Z (a new tool length). NULL, or why it can't be read.
static inline const char *mcs_axc_read (const mcs_record_t *r, const mcs_record_t *rot, const mcs_record_t *lim,
                                        const int64_t *p0, int64_t shift_z, int axes, mcs_axc_t *c)
{
    if(r->kind != McsKind_AxCurve || r->n_cont != MCS_AXC_RECORDS - 1 || rot->kind != McsKind_Cont ||
       rot->aux != MCS_CONT_AXROT || lim->kind != McsKind_Cont || lim->aux != MCS_CONT_SPLINE ||
       lim->spline_tail.n_pieces != 1)
        return "an axis curve without its two continuations";
    const mcs_piece_t *q = &lim->spline_tail.piece[0];
    if(!(q->len > 0.0f) || !(q->v_ceil > 0.0f) || !(q->a_max > 0.0f) || !(q->j_max > 0.0f) ||
       !(lim->spline_tail.v_prog > 0.0f) || !(lim->spline_tail.v_exit >= 0.0f))
        return "an axis curve with bad limits";
    c->len = (double)q->len;
    c->v_ceil = q->v_ceil;
    c->a_max = q->a_max;
    c->j_max = q->j_max;
    c->v_prog = lim->spline_tail.v_prog;
    c->v_exit = lim->spline_tail.v_exit;
    for(int k = 0; k < MCS_AXC_AXES; k++) {
        const mcs_record_t *s = k < 3 ? r : rot;            // the same fields in both records
        int i = k < 3 ? k : k - 3;
        double unit = k < 3 ? MCS_AXC_LIN_MM : MCS_AXC_ROT_DEG;
        c->p0[k] = p0[k];
        c->end[k] = s->spline.end[i] + (k == 2 ? shift_z : 0);
        c->d[0][k] = (double)s->spline.c1[i] * unit;
        c->d[1][k] = (double)s->spline.c2[i] * unit;
        c->d[2][k] = (double)(c->end[k] - p0[k]) * 1e-6;
        if(k >= axes && (c->end[k] != 0 || p0[k] != 0 || s->spline.c1[i] != 0 || s->spline.c2[i] != 0))
            return "a rotary axis the machine lacks";
    }
    return 0;
}

// The three records of a curve q[axis][4] (Bezier points, mm and degrees, absolute machine positions) that starts at p0
// (nm and millionths of a degree: where the record before it ended). *c gets it back exactly as the console will read
// it, its limits
// still to be set (mcs_axc_limits). false: a control point is further from the start ththe record holds.
static inline int mcs_axc_write (const double q[MCS_AXC_AXES][4], double len, const int64_t *p0, int axes, uint8_t flags,
                                 mcs_record_t out[MCS_AXC_RECORDS], mcs_axc_t *c)
{
    memset(out, 0, MCS_AXC_RECORDS * sizeof(*out));
    memset(c, 0, sizeof(*c));
    out[0].kind = McsKind_AxCurve;
    out[0].flags = flags;
    out[0].n_cont = MCS_AXC_RECORDS - 1;
    out[1].kind = out[2].kind = McsKind_Cont;
    out[1].aux = MCS_CONT_AXROT;
    out[2].aux = MCS_CONT_SPLINE;
    out[2].spline_tail.n_pieces = 1;
    c->len = (double)(float)len;
    out[2].spline_tail.piece[0].len = (float)len;
    for(int k = 0; k < axes; k++) {
        mcs_record_t *s = k < 3 ? &out[0] : &out[1];
        int i = k < 3 ? k : k - 3;
        double unit = k < 3 ? MCS_AXC_LIN_MM : MCS_AXC_ROT_DEG, start = (double)p0[k] * 1e-6;
        double c1 = nearbyint((q[k][1] - start) / unit), c2 = nearbyint((q[k][2] - start) / unit);
        if(!(fabs(c1) < 2147483647.0) || !(fabs(c2) < 2147483647.0))
            return 0;
        s->spline.end[i] = (int64_t)llrint(q[k][3] * 1e6);
        s->spline.c1[i] = (int32_t)c1;
        s->spline.c2[i] = (int32_t)c2;
        c->p0[k] = p0[k];
        c->end[k] = s->spline.end[i];
        c->d[0][k] = c1 * unit;
        c->d[1][k] = c2 * unit;
        c->d[2][k] = (double)(c->end[k] - p0[k]) * 1e-6;
    }
    return 1;
}

static inline void mcs_axc_put_limits (mcs_record_t out[MCS_AXC_RECORDS], const mcs_axc_t *c)
{
    out[2].spline_tail.piece[0].v_ceil = c->v_ceil;
    out[2].spline_tail.piece[0].a_max = c->a_max;
    out[2].spline_tail.piece[0].j_max = c->j_max;
    out[2].spline_tail.v_prog = c->v_prog;
    out[2].spline_tail.v_exit = c->v_exit;
}

// ---- the curve -------------------------------------------------------------------------------------------------------

// Axis k at u, from the piece's start.
static inline double mcs_axc_at (const double d[3][MCS_AXC_AXES], int k, double u)
{
    double w = 1.0 - u;
    return 3.0 * w * w * u * d[0][k] + 3.0 * w * u * u * d[1][k] + u * u * u * d[2][k];
}

// The rest of the piece from u on, exactly the same curve (a pause), starting where the machine stopped (at,
// nm and millionths of a degree: on its step grid). The limits hold for any part of the piece.
static inline void mcs_axc_rest (mcs_axc_t *c, double u, const int64_t *at)
{
    double w = 1.0 - u;
    for(int k = 0; k < MCS_AXC_AXES; k++) {
        double b12 = w * c->d[0][k] + u * c->d[1][k], b23 = w * c->d[1][k] + u * c->d[2][k], b123 = w * b12 + u * b23;
        double o = (double)(at[k] - c->p0[k]) * 1e-6;       // the stop point from the old start
        c->d[0][k] = b123 - o;
        c->d[1][k] = b23 - o;
        c->d[2][k] = (double)(c->end[k] - at[k]) * 1e-6;
        c->p0[k] = at[k];
    }
    c->len *= w;
}

// The most each derivative by distance reaches in part i of MCS_AXC_SUBS: from the part's own control points, so nothing in
// between can be higher. slack: mm (degrees) each control point may be off (the records' rounding, the step grid).
static inline void mcs_axc_bounds (const mcs_axc_t *c, int k, int i, double slack, double *m1, double *m2, double *m3)
{
    double u0 = (double)i / MCS_AXC_SUBS, u1 = (double)(i + 1) / MCS_AXC_SUBS, L = c->len;
    double e0 = c->d[0][k], e1 = c->d[1][k] - c->d[0][k], e2 = c->d[2][k] - c->d[1][k];
    // q' is a quadratic with Bezier points e0, e1, e2 (times 3 / L): its points over u0..u1 by blossoming
    double g0 = (1 - u0) * (1 - u0) * e0 + 2 * u0 * (1 - u0) * e1 + u0 * u0 * e2;
    double g1 = (1 - u0) * (1 - u1) * e0 + (u0 * (1 - u1) + u1 * (1 - u0)) * e1 + u0 * u1 * e2;
    double g2 = (1 - u1) * (1 - u1) * e0 + 2 * u1 * (1 - u1) * e1 + u1 * u1 * e2;
    double f0 = e1 - e0, f1 = e2 - e1, h0 = (1 - u0) * f0 + u0 * f1, h1 = (1 - u1) * f0 + u1 * f1;
    double p = fmax(fabs(g0), fmax(fabs(g1), fabs(g2))), q = fmax(fabs(h0), fabs(h1));
    *m1 = 3.0 * fmax(p - 2.0 * slack, 0.0) / L;
    *m2 = 6.0 * fmax(q - 4.0 * slack, 0.0) / (L * L);
    *m3 = 6.0 * fmax(fabs(f1 - f0) - 8.0 * slack, 0.0) / (L * L * L);
}

// The writer: this piece's ceiling, acceleration and jerk for a machine, with `share` (0 to 1) of each axis's acceleration
// and jerk kept for following the curve. No axis passes its limits anywhere on the piece at any speed, acceleration and
// jerk up to these. A low share leaves more to speed up with, a high one a higher speed. v_most: no ceiling above it.
static inline void mcs_axc_limits (mcs_axc_t *c, const mcs_axc_lim_t *lim, double share, double v_most)
{
    double v = v_most, a = 1e9, j = 1e12, m1, m2, m3;
    for(int k = 0; k < lim->n; k++) for(int i = 0; i < MCS_AXC_SUBS; i++) {
        mcs_axc_bounds(c, k, i, 0.0, &m1, &m2, &m3);
        if(m1 > 1e-12) v = fmin(v, lim->v[k] / m1);
        if(m2 > 1e-12) v = fmin(v, sqrt(share * lim->a[k] / m2));
        if(m3 > 1e-12) v = fmin(v, cbrt(share * lim->j[k] / m3));
    }
    for(int k = 0; k < lim->n; k++) for(int i = 0; i < MCS_AXC_SUBS; i++) {
        mcs_axc_bounds(c, k, i, 0.0, &m1, &m2, &m3);
        if(m1 > 1e-12) a = fmin(a, (lim->a[k] - m2 * v * v) / m1);
        if(m2 > 1e-12) a = fmin(a, 0.5 * (lim->j[k] - m3 * v * v * v) / (3.0 * m2 * v));
    }
    for(int k = 0; k < lim->n; k++) for(int i = 0; i < MCS_AXC_SUBS; i++) {
        mcs_axc_bounds(c, k, i, 0.0, &m1, &m2, &m3);
        if(m1 > 1e-12) j = fmin(j, (lim->j[k] - m3 * v * v * v - 3.0 * m2 * v * a) / m1);
    }
    c->v_ceil = (float)v;
    c->a_max = (float)a;
    c->j_max = (float)j;
}

// The console: the first axis these limits could take past the machine's (0 X ... 5 C), -1 when none. The same bound the
// writer used, so a spool written for these limits always passes, with 0.1 % and the start's place on the step grid
// (half a step an axis) to spare. what: 0 speed, 1 acceleration, 2 jerk.
static inline int mcs_axc_over (const mcs_axc_t *c, const mcs_axc_lim_t *lim, const double *half_step, int *what)
{
    double v = c->v_ceil, a = c->a_max, j = c->j_max, m1, m2, m3;
    for(int k = 0; k < lim->n; k++) for(int i = 0; i < MCS_AXC_SUBS; i++) {
        mcs_axc_bounds(c, k, i, half_step[k], &m1, &m2, &m3);
        if((*what = 0, m1 * v > lim->v[k] * 1.001 + 1e-6) || (*what = 1, m2 * v * v + m1 * a > lim->a[k] * 1.001 + 1e-6) ||
           (*what = 2, m3 * v * v * v + 3.0 * m2 * v * a + m1 * j > lim->j[k] * 1.001 + 1e-6))
            return k;
    }
    return -1;
}

// The fastest the join from piece b to piece c may be passed: no axis's speed may step by more than MCS_AXC_STEP times its
// acceleration over 1 ms. 1e30: the slopes match (within the rounding).
static inline double mcs_axc_join (const mcs_axc_t *b, const mcs_axc_t *c, const mcs_axc_lim_t *lim)
{
    double v = 1e30;
    for(int k = 0; k < lim->n; k++) {
        double unit = k < 3 ? MCS_AXC_LIN_MM : MCS_AXC_ROT_DEG;
        double step = fabs(3.0 * c->d[0][k] / c->len - 3.0 * (b->d[2][k] - b->d[1][k]) / b->len);
        step -= 6.0 * unit * (1.0 / c->len + 1.0 / b->len);
        if(step > 1e-9)
            v = fmin(v, MCS_AXC_STEP * lim->a[k] * MCS_AXC_TICK / step);
    }
    return v;
}

// The lowest and highest an axis's control points reach (nm, millionths of a degree): the whole piece lies between.
static inline void mcs_axc_reach (const mcs_axc_t *c, int k, double *lo, double *hi)
{
    *lo = *hi = 0.0;
    for(int i = 0; i < 3; i++) {
        *lo = fmin(*lo, c->d[i][k]);
        *hi = fmax(*hi, c->d[i][k]);
    }
    *lo += (double)c->p0[k] * 1e-6;
    *hi += (double)c->p0[k] * 1e-6;
}

#endif
