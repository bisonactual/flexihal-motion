// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/* Private helpers: weighted-op accounting and tiny math wrappers.
 * Weights approximate Cortex-M33 FPU costs: add/sub/mul/fma/cmp 1, div 14,
 * sqrt 14. MC_OPS(n) is compiled in unconditionally for the spike; the
 * production build can define MC_NO_PROFILE to drop it. */
#ifndef MC_INTERNAL_H
#define MC_INTERNAL_H

#include <math.h>
#include <stdint.h>
#include "motioncore.h"

extern uint32_t mc_ops;          /* running op counter (reset by callers) */

#ifdef MC_NO_PROFILE
#define MC_OPS(n) ((void)0)
#else
#define MC_OPS(n) (mc_ops += (uint32_t)(n))
#endif

static inline mc_real mc_sqrt(mc_real x) { MC_OPS(14); return sqrtf(x); }
static inline mc_real mc_div(mc_real a, mc_real b) { MC_OPS(14); return a / b; }
static inline mc_real mc_min(mc_real a, mc_real b) { MC_OPS(1); return a < b ? a : b; }
static inline mc_real mc_max(mc_real a, mc_real b) { MC_OPS(1); return a > b ? a : b; }
static inline mc_real mc_abs(mc_real a) { MC_OPS(1); return a < 0 ? -a : a; }

/* evaluate one constant-jerk phase at local time t (11 weighted ops) */
static inline void mc_phase_eval(const mc_phase *p, mc_real t,
                                 mc_real *s, mc_real *v, mc_real *a)
{
    MC_OPS(11);
    *a = p->a0 + p->j * t;
    *v = p->v0 + (p->a0 + 0.5f * p->j * t) * t;
    *s = p->s0 + (p->v0 + (0.5f * p->a0 + (1.0f / 6.0f) * p->j * t) * t) * t;
}

/* displacement within a phase at local time t, relative to the phase start
   (6 weighted ops): small numbers, so float32 keeps nanometre resolution */
static inline mc_real mc_phase_disp(const mc_phase *p, mc_real t)
{
    MC_OPS(6);
    return (p->v0 + (0.5f * p->a0 + (1.0f / 6.0f) * p->j * t) * t) * t;
}

/* distance and end velocity of a whole phase */
static inline void mc_phase_end(const mc_phase *p, mc_real *s, mc_real *v, mc_real *a)
{
    mc_phase_eval(p, p->t, s, v, a);
}

#endif
