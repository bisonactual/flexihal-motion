/*
  stepper.h - stepper motor driver: executes motion plans of planner.c using the stepper motors

  Part of grblHAL

  Copyright (c) 2019-2025 Terje Io
  Copyright (c) 2011-2016 Sungeun K. Jeon for Gnea Research LLC
  Copyright (c) 2009-2011 Simen Svale Skogsrud

  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include "planner.h"

#ifndef _STEPPER_H_
#define _STEPPER_H_

typedef enum {
    SquaringMode_Both = 0,  //!< 0
    SquaringMode_A,         //!< 1
    SquaringMode_B,         //!< 2
} squaring_mode_t;

typedef enum {
    Ramp_Accel,
    Ramp_Cruise,
    Ramp_Decel,
    Ramp_DecelOverride
} ramp_type_t;

/*! \brief Holds the planner block Bresenham algorithm execution data for the segments in the segment buffer.

__NOTE:__ This data is copied from the prepped planner blocks so that the planner blocks may be
 discarded when entirely consumed and completed by the segment buffer. Also, AMASS alters this
 data for its own use. */
typedef struct st_block {
    uint_fast8_t id;                  //!< Id may be used by driver to track changes
    struct st_block *next;            //!< Pointer to next element in cirular list of blocks
    steps_t steps;
    uint32_t step_event_count;
    float steps_per_mm;
    float millimeters;
    float programmed_rate;
    char *message;                     //!< Message to be displayed when block is executed
    output_command_t *output_commands; //!< Output commands (linked list) to be performed when block is executed
    axes_signals_t direction;
    gc_override_flags_t overrides;     //!< Block bitfield variable for overrides
    bool backlash_motion;
    bool dynamic_rpm;                  //!< Tracks motions that require dynamic RPM adjustment
    bool adjust;                       //!< Timed segments: pos_adjust is to be applied when the block starts
    int32_t pos_adjust[N_AXIS];        //!< Timed segments: steps of the motor's that are not the tool's (backlash
                                       //!< compensation), taken off the counted position as the block starts
    offset_id_t offset_id;
    spindle_ptrs_t *spindle;           //!< Pointer to current spindle for motions that require dynamic RPM adjustment
    uint32_t tag;                      //!< Timed segments: the caller's tag for the piece (0 for planner blocks)
    uint32_t line_number;              //!< Line number of the planner block, for reporting the line being executed
} st_block_t;

typedef struct st_segment {
    uint_fast8_t id;                    //!< Id may be used by driver to track changes
    struct st_segment *next;            //!< Pointer to next element in cirular list of segments
    st_block_t *exec_block;             //!< Pointer to the block data for the segment
    uint32_t cycles_per_tick;           //!< Step distance traveled per ISR tick, aka step rate.
    float current_rate;
    float target_position;              //!< Target position of segment relative to block start, used by spindle sync code
    uint_fast16_t n_step;               //!< Number of step events to be executed for this segment
    uint_fast16_t spindle_pwm;          //!< Spindle PWM to be set at the start of segment execution
    float spindle_rpm;                  //!< Spindle RPM to be set at the start of the segment execution
    ramp_type_t ramp_type;              //!< Segment ramp type
    bool spindle_sync;                  //!< True if block is spindle synchronized
    bool cruising;                      //!< True when in cruising part of profile, only set for spindle synced moves
    uint_fast8_t amass_level;           //!< Indicates AMASS level for the ISR to execute this segment
    spindle_update_pwm_ptr update_pwm;  //!< Valid pointer to spindle.update_pwm() if set spindle speed at the start of the segment execution
    spindle_update_rpm_ptr update_rpm;  //!< Valid pointer to spindle.update_rpm() if set spindle speed at the start of the segment execution
} segment_t;

//! Stepper ISR data struct. Contains the running data for the main stepper ISR.
typedef struct stepper {
    bool new_block;                 //!< Set to true when a new block is started, might be referenced by driver code for advanced functionality.
    axes_signals_t dir_changed;     //!< Per axis bits set to true on direction changes, might be referenced by driver for advanced functionality.
    axes_signals_t step_out;        //!< The stepping signals to be output.
    axes_signals_t dir_out;         //!< The direction signals to be output. The direction signals may be output only when \ref stepper.dir_change is true to reduce overhead.
    uint_fast8_t amass_level;       //!< AMASS level for this segment.
    uint_fast16_t step_count;       //!< Steps remaining in line segment motion.
    uint32_t step_event_count;      //!< Number of step pulse events to be output by this segment.
    steps_t steps;                  //!< Number of step pulse event events per axis step pulse generated.
    steps_t counter;                //!< Counter variables for the Bresenham line tracer.
//    uint_fast16_t spindle_pwm;
    st_block_t *exec_block;         //!< Pointer to the block data for the segment being executed.
    segment_t *exec_segment;        //!< Pointer to the segment being executed.
} stepper_t;

#if ENABLE_JERK_ACCELERATION

//#define JERK_LOG 400

#ifdef JERK_LOG

typedef struct {
    uint32_t idx, rd, d, ru;
    float accel, max_accel, jerk;
    struct {
        float s, s0, v, v0, a0, da, t, mm_remaining, time_var;
        uint32_t time;
        uint32_t n_step;
        uint32_t acc_step;
        bool accel;   // accelerating
        bool ramp_down; // accel ramp down
    } data[400];

} jlog_t;

#endif

#endif

// Initialize and setup the stepper motor subsystem
void stepper_init (void);

// Enable steppers, but cycle does not start unless called by motion control or realtime command.
void st_wake_up (void);

// Immediately disables steppers
void st_go_idle (void);

// Returns true if motion is ongoing
bool st_is_stepping (void);

// Reset the stepper subsystem variables
void st_reset (void);

// Called by spindle_set_state() to inform about RPM changes.
void st_rpm_changed (float rpm);

// Changes the run state of the step segment buffer to execute the special parking motion.
void st_parking_setup_buffer (void);

// Restores the step segment buffer to the normal run state after a parking motion.
void st_parking_restore_buffer (void);

// Reloads step segment buffer. Called continuously by realtime execution system.
void st_prep_buffer (void);

// Called by planner_recalculate() when the executing block is updated by the new plan.
void st_update_plan_block_parameters (bool fast_hold);

/*! \brief Timed segments: straight pieces of motion with their own duration, handed to the stepper directly,
bypassing the planner. Used for motion timed elsewhere (S-curve playback from a spool).
*/
#define ST_TIMED_SEGMENTS 1

// Adds one piece: steps per axis (signed), its duration, its speed for reporting, and a tag.
// Returns false if the segment buffer is full.
bool st_timed_push (const int32_t *delta_steps, float duration_s, float rate_mm_min, uint32_t tag);
#define ST_TIMED_OUTPUTS 1  // spool-motioncore: st_timed_set_outputs (M62/M63 on timed blocks)
void st_timed_set_outputs (struct output_command *cmds);
#define ST_TIMED_ADJ 1  // spool-motioncore: st_timed_push_adj, pos_adjust and st_adjusted are here
bool st_timed_push_adj (const int32_t *delta_steps, const int32_t *pos_adjust, float duration_s, float rate_mm_min, uint32_t tag);
// Free segment slots.
uint_fast8_t st_timed_room (void);
// True while segments are queued.
bool st_timed_pending (void);
// Tag of the piece being executed, 0 if none.
uint32_t st_timed_exec_tag (void);

/*! \brief Motion back end (spool-motioncore): an outside scheduler that owns segment preparation for the
planner's ordinary blocks, through timed segments; grblHAL's own prep still runs system motions (homing,
parking). The planner buffer stays the queue: the back end discards each block when it has finished
preparing it, as the prep does. Every hook is optional.
*/
typedef struct {
    bool (*prep)(void);             //!< From st_prep_buffer(): fill the segment buffer. True if it did.
    void (*planner_reset)(void);    //!< From plan_reset(): every queued block was discarded.
    void (*reset)(void);            //!< From st_reset(): the stepper and its buffers were reset.
    volatile uint8_t watch;         //!< The probe watch on the back end's motion: 0 off, 1 armed once the probe reads
                                    //!< clear, 2 armed. The stepper interrupt reads the probe as the probe cycle does.
    volatile bool contact;          //!< Set by the interrupt at a contact (sys.probe_position latched); the watch is off.
} st_backend_t;

extern st_backend_t st_backend;
extern volatile int32_t st_adjusted[N_AXIS];   // spool-motioncore: the pos_adjust steps applied so far, per axis
// Motion the producer of timed segments still holds besides the queued ones (motioncore's pieces on the spool
// path, which grblHAL's planner never sees): a cycle start resumes on it too, after a hold. NULL: none.
void st_timed_set_more (bool (*more)(void));
// True while segments are queued or the producer holds more motion.
bool st_timed_ready (void);

// Called by realtime status reporting if realtime rate reporting is enabled in config.h.
float st_get_realtime_rate (void);

// Returns the line number of the block the steppers are executing, or of the last one executed.
uint32_t st_get_executing_line_number (void);

void stepper_driver_interrupt_handler (void);

offset_id_t st_get_offset_id (void);
axes_signals_t st_get_enable_out (void);

#endif
