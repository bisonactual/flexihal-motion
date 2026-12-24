// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  spool_fmt.h - the FIX64 spool record: 64 bytes, little-endian, one layout for BearCAM's
  writer on the PC  and the console's reader (mc_spool.c).

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).
*/

#ifndef _SPOOL_FMT_H_
#define _SPOOL_FMT_H_

#include <stddef.h>
#include <stdint.h>

#define MCS_RECORD_SIZE 64
#define MCS_VERSION 1
#define MCS_VERSION_AXCURVE 2       // a spool with axis curves (kind 16). A console that can't run them refuses it at the
                                    // start, not at the first curve; every other spool stays version 1

typedef enum {
    McsKind_Line = 1,
    McsKind_Arc = 2,
    McsKind_Spline = 3,         // a Bezier span
    McsKind_Output = 4,         // M62-M65: an aux output (Fusion's post puts dust extraction on M64 P0)
    McsKind_Message = 5,        // (MSG,...): shown as the next motion record starts; aux its length
    McsKind_GCode = 6,          // a G-code line run at rest at its point (G10 L1/L2/L10/L20 only); text as a message's
    McsKind_ProgramStop = 7,    // M0 (aux 0) or M1 (aux 1): the job pauses at its point
    McsKind_Spindle = 8,
    McsKind_Coolant = 9,
    McsKind_Dwell = 10,
    McsKind_ToolChange = 11,
    McsKind_Probe = 12,         // a probing cycle, run by grblHAL at rest
    McsKind_End = 13,
    McsKind_Header = 14,
    McsKind_Cont = 15,
    McsKind_AxCurve = 16        // every axis a cubic over the tool tip's distance; its layout, version and rules are
                                // mc_axcurve.h's (its records reuse the spline record's and its continuation's fields)
} mcs_kind_t;

#define MCS_FLAG_OVR_MASK 0x03      // override class: MC_OVR_FEED, MC_OVR_RAPID, MC_OVR_NONE
#define MCS_FLAG_ROTARY 0x04        // the record's rotary ends follow in a continuation (aux 1): line records only;
                                    // its piece's measure counts degrees as mm
#define MCS_FLAG_GOES_ON 0x08       // the program line goes on in the next record (a G28's intermediate point): single
                                    // block does not stop after this one

#define MCS_STOP_M0 0               // aux of a program stop record: M0, always stops
#define MCS_STOP_M1 1               // M1: stops while grblHAL's optional stop is on, as the record runs
#define MCS_STOP_HAND 2             // G88's stop: in place, the operator retracts by hand; RESUME goes on from there
// The console's record kinds, as $MCS reports them (|kinds=): a sender writes only those (older consoles: 8-11).
#define MCS_KINDS "1,2,3,4,5,6,7,8,9,10,11,12,16"
#define MCS_STOPS "0,1,2"           // the program stop auxes this console takes (M0, M1, G88's hand retract)

#define MCS_ARC_PLANE_MASK 0x03     // aux of an arc: 0 XY, 1 ZX, 2 YZ
#define MCS_ARC_CW 0x04
#define MCS_ARC_TURNS_SHIFT 16

// A spline record: one cubic Bezier span P0 -> P3, P0 the
// previous record's end. Its end in nm, its inner control points as int32 nm offsets from P0. Its ceiling pieces (at least
// one, summing to the span's length) and v_prog, v_exit in continuations aux MCS_CONT_SPLINE, 2 pieces each, at most
// MCS_SPLINE_CONT of them. aux MCS_SPLINE_JOINED: the span's last piece goes on into the next record's first piece
// (a spline record, the same limits, no pinch between them): the console plans them as one piece.
#define MCS_SPLINE_JOINED 0x01
#define MCS_SPLINE_CONT 8

#define MCS_SPINDLE_OFF 0           // aux of a spindle record: M5
#define MCS_SPINDLE_CW 1            // M3
#define MCS_SPINDLE_CCW 2           // M4
#define MCS_COOLANT_FLOOD 1         // value bits of a coolant record: M8
#define MCS_COOLANT_MIST 2          // M7 (0: M9)

// An output record (McsKind_Output, the op layout): aux bits 0-7 the port P, MCS_OUTPUT_SYNC for M62/M63 (switched as
// the next motion record starts; clear: M64/M65, switched at its point on the path, at rest, as coolant is);
// value 1 on, 0 off. MCS_OUTPUT_ANALOG (M67/M68) is reserved: refused.
#define MCS_OUTPUT_PORT(aux) ((aux) & 0xFFu)
#define MCS_OUTPUT_SYNC 0x100u
#define MCS_OUTPUT_ANALOG 0x200u

// A probe record: one
// touch cycle, run by grblHAL at rest at its point on the path, as a tool change is: a probing move towards target
// (machine coordinates) at feed; with latch_feed, it backs off `back` mm along the move from the contact and touches
// again at latch_feed. The machine stays where the touch left it; the next motion record starts there. Its result is
// told to the sender, [MCS:PROBE|record=N|contact=0/1|mpos=x,y,z] (the trigger point), and the record's rule (aux)
// says what it sets:
//   MCS_PROBE_CHECK   nothing (a measurement; G38.2/G38.4 end the job without contact, G38.3/G38.5 do not); with
//                     tol > 0, a trigger point further than tol from `value` (the work coordinate, active system,
//                     along MCS_PROBE_AXIS) pauses the job there;
//   MCS_PROBE_WCS     the work offset of axis MCS_PROBE_AXIS(aux) in system MCS_PROBE_CS(aux) (1-9: G54-G59.3; 0:
//                     the active one) so that the trigger point is at work coordinate `value` (the PC applies the
//                     probe's radius). Changing the active system makes the rest of the spool stale: the job pauses
//                     and BearCAM sends the rest ($MCS=CONT: the PC respools);
//   MCS_PROBE_TOOL    the tool length offset, G43.1 Z = trigger Z - value (value: the machine Z at which a tool of
//                     length 0 would trigger, the toolsetter's reference): with tool blocks the rest of the stretch is
//                     shifted by it as at a tool change (a length outside the tool block's range, or a shifted
//                     stretch outside the Z travel, pauses the job as a refused tool change does); without them the
//                     rest is stale, as for a work offset;
//   MCS_PROBE_PC      nothing: the job pauses at the probe for the PC, which computes from the touches reported (a bore's
//                     centre, a corner, a rotation), writes the offset and sends the rest by
//                     CONT (or RESUMEs when nothing changed).
// A probe record runs only in a stretch whose tool block has MCS_TOOL_PROBE (the job ends otherwise); always on the
// probe input.
// Both write from the latched trigger point, not from where the machine stopped after it: more exact than G10 L20 on
// the G-code path (which takes the stopped position, past the trigger by the deceleration), so a spooled job and the
// same program streamed set offsets differing by that deceleration distance .
// The PC writes the first motion record after a probe with limits that hold in any direction (the axes' smallest), as
// the probe's stop point is not known to it.
#define MCS_PROBE_G38_MASK 0x03     // aux bits 0-1: 0 G38.2, 1 G38.3, 2 G38.4, 3 G38.5
#define MCS_PROBE_RULE(aux) (((aux) >> 4) & 0x0Fu)
#define MCS_PROBE_CHECK 0
#define MCS_PROBE_WCS 1
#define MCS_PROBE_TOOL 2
#define MCS_PROBE_PC 3
#define MCS_PROBE_AXIS(aux) (((aux) >> 8) & 0x03u)      // 0 X, 1 Y, 2 Z
#define MCS_PROBE_CS(aux) (((aux) >> 12) & 0x0Fu)       // 0: the active system, 1-9: G54-G59.3
#define MCS_PROBE_AUX(g38, rule, axis, cs) ((uint32_t)(g38) | ((uint32_t)(rule) << 4) | ((uint32_t)(axis) << 8) | \
                                            ((uint32_t)(cs) << 12))

#define MCS_CONT_ROTARY 1           // aux of a continuation: A, B, C ends (int64 millionths of a degree, absolute machine)
#define MCS_ROTARY_AXES 3           // A, B, C: grblHAL's axes 3, 4, 5
#define MCS_CONT_ARC 2              // aux of a continuation: power, ceiling pieces
#define MCS_CONT_SPLINE 3           // aux of a continuation: a spline span's power, ceiling pieces, v_prog, v_exit
#define MCS_CONT_TEXT 4             // aux of a continuation: 48 more bytes of a message's text
#define MCS_CONT_AXROT 5            // aux of a continuation: an axis curve's A, B, C (mc_axcurve.h)
#define MCS_CONT_MACHINE 6          // aux of the header's continuation: the axis curves' layout, machine and work zero
// A header's continuations 8, after the machine's if it has one: the rows of the machine's tool table the job was made with
// (the board's table is the source of truth, a job whose tool is missing from it does not
// start). Every tool the job loads, and the one it starts with if it cuts with it.
#define MCS_CONT_TOOLS 8            // aux of a header's continuation: 6 rows
#define MCS_TOOLS_NONE 0xFFFFFFFFu  // an unused row
#define MCS_MSG_MAX 144             // a message's text: its record's 48 bytes and up to 2 continuations

// The header's flags. MCS_HDR_CONTINUES: the spool is the rest of a paused job, from the pause's stop point (with the
// tool length set now), sent after $MCS=CONT and run by $MCS=RESUME (a changed work
// offset is respooled by the PC). Its first motion record starts at that point.
#define MCS_HDR_CONTINUES 0x01

typedef struct {
    float len, v_ceil, a_max, j_max;    // mm, mm/s, mm/s^2, mm/s^3
} mcs_piece_t;

// The tool a stretch of the job was computed for: in the header for the first tool,
// in each tool change record for the tool it loads. All zero (flags 0) in spools written before it: then a tool
// length offset that changes during the job ends the job, as before. With MCS_TOOL_INFO, the controller takes a new
// tool length at a tool change (or when the operator changes the tool during a pause) by shifting the rest of the
// stretch in Z by (live offset - tlo), if that shift is within [shift_lo, shift_hi] (the PC's clearance check: a
// longer tool leaves less room above a tilted part) and z_min..z_max shifted stays inside the machine's travel.
#define MCS_TOOL_INFO 0x01          // the fields below are set
#define MCS_TOOL_NO_LIFT 0x02       // an undercutting tool (T-slot, dovetail, lollipop): never lifted straight out
#define MCS_TOOL_PROBE 0x04         // the probe: probe records run only in its stretch, the spindle stays off

typedef struct {
    int64_t z_min, z_max;       // nm, machine Z: the lowest and highest point of the stretch, as written
    uint32_t flags;             // MCS_TOOL_*
    float tlo;                  // mm: the tool length offset (G43.1 Z / the tool table's) the stretch was computed with
    float shift_lo, shift_hi;   // mm: the tool length differences the PC accepts (live - tlo)
} mcs_tool_t;

typedef struct {
    uint32_t seq;               // place in the spool, from 1
    uint8_t kind;               // mcs_kind_t
    uint8_t flags;
    uint16_t n_cont;            // continuation records that follow and belong to this one
    uint32_t crc;               // crc32 of the 64 bytes with this field zero
    uint32_t aux;               // by kind
    union {
        struct {                // McsKind_Line: one piece
            int64_t end[3];     // X, Y, Z, nm (machine coordinates)
            float v_prog, v_exit, power, v_ceil, a_max, j_max;
        } line;
        struct {                // McsKind_Arc: pieces and power in continuations
            int64_t end[3];
            int64_t centre[2];  // in the arc's plane, nm
            float v_prog, v_exit;
        } arc;
        struct {                // McsKind_Spline: one Bezier span; pieces, v_prog, v_exit in continuations
            int64_t end[3];     // P3, nm (machine coordinates)
            int32_t c1[3];      // P1 - P0, nm
            int32_t c2[3];      // P2 - P0, nm
        } spline;
        struct {                // McsKind_Header
            uint32_t version;
            uint32_t stamp;     // crc32 of the controller's limit settings as the PC read them
            float tolerance;    // mm, the compressor's band
            uint32_t flags;     // MCS_HDR_*: 0 in spools written before them
            mcs_tool_t tool;    // the first tool's stretch (to the first tool change)
        } header;
        struct {                // McsKind_Cont, aux MCS_CONT_ARC
            float power;
            uint32_t n_pieces;  // in this continuation, 1..2
            mcs_piece_t piece[2];
            uint32_t reserved[2];
        } arc_tail;
        struct {                // McsKind_Cont, aux MCS_CONT_SPLINE
            float power;
            uint32_t n_pieces;  // in this continuation, 1..2
            mcs_piece_t piece[2];
            float v_prog;       // mm/s (the first continuation's is read)
            float v_exit;       // mm/s: the junction pinch at the span's end (1e30 inside a spline)
        } spline_tail;
        struct {                // McsKind_Cont, aux MCS_CONT_ROTARY: after a line record with
                                // MCS_FLAG_ROTARY, its n_cont 1. All three written; one that doesn't move repeats its
                                // previous end; one the console doesn't have (beyond N_AXIS) is 0.
            int64_t end[MCS_ROTARY_AXES];   // A, B, C, millionths of a degree (degrees x 1e6, the nanometres' scale),
                                            // absolute machine positions
            uint32_t reserved[6];
        } rotary;
        struct {                // McsKind_Cont, aux MCS_CONT_MACHINE (mc_axcurve.h), the header's: a spool with axis curves
                                // has one, and runs only on the machine it was made for
            uint8_t fingerprint[16];    // the machine's description, calibration and all: SHA-256's first 128 bits
            uint16_t layout;    // MCS_AXC_LAYOUT
            uint8_t type;       // 1 both rotary axes in the table, 2 one table, 3 head and table, 4 both in the head
            uint8_t flags;
            uint8_t slot[3];    // the controller axis (3 A, 4 B, 5 C; 0 none) of each rotary axis, the part's last
            uint8_t reserved0;
            float zero[5];      // the work zero the curves were made with: X Y Z mm, then A, B degrees
            uint32_t reserved;
        } machine;
        struct {                // McsKind_Cont, aux MCS_CONT_TOOLS, the header's
            struct {
                uint32_t id;    // the tool's number in the machine's tool table (MCS_TOOLS_NONE: no row here)
                float tlo;      // mm: the Z offset it had there; not a number: it had none, the tool change measures it
            } row[6];
        } tools;
        struct {                // non-motion kinds, run at rest at their point on the path
            float value;        // spindle: rpm (aux MCS_SPINDLE_*); coolant: MCS_COOLANT_* bits; dwell: s; tool
            uint32_t reserved0;
            mcs_tool_t tool;    // tool change: the stretch it starts (to the next tool change or the end)
            uint32_t reserved[2];
        } op;
        struct {                // McsKind_Probe
            int64_t target[3];  // nm, machine coordinates: where the probing move ends without contact
            float feed;         // mm/min, the first touch
            float latch_feed;   // mm/min, the second, slow touch (0: one touch)
            float back;         // mm backed off along the move before the second touch
            float value;        // the rule's value (MCS_PROBE_WCS: work coordinate, mm; MCS_PROBE_TOOL: machine Z, mm)
            float tol;          // mm, MCS_PROBE_CHECK: the deviation that pauses the job (0: report only)
            uint32_t reserved;
        } probe;
        uint8_t raw[48];
    };
} mcs_record_t;

_Static_assert(sizeof(mcs_record_t) == MCS_RECORD_SIZE, "a FIX64 record is 64 bytes");
_Static_assert(sizeof(mcs_tool_t) == 32, "the tool block is 32 bytes");
_Static_assert(offsetof(mcs_record_t, header.tool) == 32 && offsetof(mcs_record_t, op.tool) == 24,
               "the tool block's place in the header and in a tool change record");
_Static_assert(offsetof(mcs_record_t, rotary.end) == 16 && offsetof(mcs_record_t, rotary.reserved) == 40,
               "the rotary continuation's layout ");
_Static_assert(offsetof(mcs_record_t, probe.value) == 52, "the probe record's layout");
_Static_assert(offsetof(mcs_record_t, spline.c1) == 40 && offsetof(mcs_record_t, spline.c2) == 52 &&
               offsetof(mcs_record_t, spline_tail.piece) == 24 && offsetof(mcs_record_t, spline_tail.v_exit) == 60,
               "the spline record's layout ");

_Static_assert(offsetof(mcs_record_t, tools) == 16 && sizeof(((mcs_record_t *)0)->tools) == 48, "the tool rows' layout");
_Static_assert(offsetof(mcs_record_t, machine.layout) == 32 && offsetof(mcs_record_t, machine.zero) == 40,
               "the machine continuation's layout");

#endif
