// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_adapter.h - motioncore as grblHAL's motion planner (spool-motioncore): the piece source interface

  On the G-code path the adapter takes its pieces from grblHAL's planner buffer. A spool job (mc_spool.c, the
  spool path in spool_fmt.h) hands it pieces instead: lines and arcs with their own limits, ceilings,
  programmed speed, override class and junction pinch, already planned by BearCAM on the PC.

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).
*/

#ifndef _MC_ADAPTER_H_
#define _MC_ADAPTER_H_

#include <stdbool.h>
#include <stdint.h>

#include "grbl/hal.h"
#include "motioncore.h"

typedef enum {
    McPiece_Line = 0,
    McPiece_Arc = 1,
    McPiece_Spline = 2,         // S4: a piece along spline spans the source handed before it
    McPiece_Span = 3,           // S4: not a piece: one Bezier span's geometry, for the spline pieces after it
    McPiece_Axes = 4,           // S6: a piece along the axis curve handed just before it, the whole of it
    McPiece_AxSpan = 5          // S6: not a piece: that curve's geometry (axc): every axis a cubic over the distance
} mc_piece_kind_t;

// One cubic Bezier span: P0 exact in nm, the control points as offsets from it in mm, its length in the pieces'
// measure (the sum of its ceiling pieces' lengths: the adapter maps a distance into the span to the fraction of it,
// mc_curve.h), the source's tag for it (its record).
typedef struct {
    int64_t p0[3];
    double d[3][3];             // P1 - P0, P2 - P0, P3 - P0, mm
    double len;
    uint32_t tag;
} mc_span_src_t;

// An axis curve (mc_axcurve.h): where it starts, exact in nm and millionths of a degree, and its Bezier points from
// there, mm and
// degrees, every axis; its length and tag. The distance into it over its length is the cubics' parameter: no search.
typedef struct {
    int64_t p0[N_AXIS];
    double d[3][N_AXIS];
    double len;
    uint32_t tag;
} mc_axc_src_t;

typedef struct {
    mc_piece_kind_t kind;
    int32_t end[N_AXIS];        // end position, machine steps
    // Arcs: the plane's two axes, the centre in machine mm, the signed sweep in radians (positive = counter-
    // clockwise in the plane ax0 -> ax1). Axes outside the plane move linearly with the arc length (helix).
    uint8_t ax0, ax1;
    double c0, c1, sweep;
    // Splines (McPiece_Spline): the piece starts `span_back` spans before the newest span handed (0: in it), d0 mm into
    // that span. McPiece_Span: span is the geometry (nothing else is read).
    uint32_t span_back;
    double d0;
    union {
        mc_span_src_t span;
        mc_axc_src_t axc;
    };
    mc_seg seg;                 // len, v_ceil, v_prog, v_exit, a_max, j_max, ovr
    mc_real v_join;             // junction pinch with the previous piece (1e30: none, or already in its v_exit)
    uint32_t tag;               // the source's id for the piece (the spool record's seq)
    // Synchronised outputs (M62/M63): switched as this piece's motion starts (within its first 1 ms tick)
    uint8_t out_n;              // 0-2
    uint8_t out_port[2];
    bool out_on[2];
    bool notify;                // a message waits for this piece: mc_adapter_reached gives its tag when the motion
                                // reaches it
} mc_piece_t;

typedef struct {
    // The next piece, if one is available now. Called from the foreground; false = nothing yet (more may come).
    bool (*next)(mc_piece_t *piece);
    // The piece with this tag was executed to its end (its storage may be reused).
    void (*retired)(uint32_t tag);
} mc_source_t;

// Take pieces from src instead of grblHAL's planner (NULL: back to the planner). Only at rest.
bool mc_adapter_set_source (const mc_source_t *src);
// From rest: feed and tick until the stepper holds segments, so a cycle can start on them. False if no piece.
bool mc_adapter_prime (void);
// Spline spans the adapter can take now (a source hands one only when this is above 0).
uint32_t mc_adapter_span_room (void);
// Pieces with synchronised outputs or a message (out_n, notify) the adapter can take now (as for spans).
uint32_t mc_adapter_out_room (void);
// The start (P0, machine nm) of the held spline span with this tag (after a hold, before the reset): false if none.
bool mc_adapter_span_start (uint32_t tag, int64_t *p0);
// The same for an axis curve: every axis, nm and millionths of a degree.
bool mc_adapter_axc_start (uint32_t tag, int64_t *p0);
// The core's state (MC_IDLE ... MC_DONE).
mc_state mc_adapter_state (void);
// At rest after a hold: the piece the machine stopped in (its tag), how far along it (0..1), an arc's whole sweep. In
// a spline piece: the span it stopped in (the span's tag) and how far along the span (0..1).
// 1 found, 0 no piece held, -1 not yet (the planner side still applying commands: ask again).
int mc_adapter_stopped_in (uint32_t *tag, double *u, double *sweep);
// The next piece marked notify that the motion has reached (in order): true and its tag, false if none waits.
bool mc_adapter_reached (uint32_t *tag);
// The spool path's console module (mc_spool.c), set up by mc_adapter_init().
void mc_spool_init (void);
int mc_spool_job (uint32_t *executing, bool *complete);   // the spool's job, for other plugins (mc_spool.c)

#endif
