// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_home.c - the homing trip report (commissioning: lost steps found by homing again after each sweep).

  Part of spool-motioncore; included at the end of mc_spool.c (one translation unit, as mc_profile.c and mc_trace.c).

  After a successful $H the board pushes where each homing switch tripped, in mm, in the frame the machine held
  before that $H (the MPos it showed): `[MCHOME:X=-123.4560|Y=-45.0000|Y2=-45.0120|Z=3.2100]` (the = keeps Y2 apart
  from a Y value starting with 2). Only the axes that $H homed; Y2 is the second switch of an auto-squared pair, in
  Y's
  frame (Y2 - Y is the squaring before the squaring). The trip is the final locate phase's, as grblHAL's homing loop
  first sees the switch. With nothing lost since the last homing, each value is that axis's home position again; a
  difference is steps lost (or gained) since. `$MCS=HOME` answers the last line.

  Homing is grblHAL's own motion (machine_limits.c homing_cycle), not motioncore's, and its position is not the motors'
  during it: each phase zeroes its axes' positions at its start (seek, pull-off, locate), and an axis locked at its
  switch keeps counting while the others still move (the stepper masks its pulses, not its count: found on the A7, X
  reported 2.04 mm past its switch while Y finished). So the board follows each motor itself, in the
  pre-homing frame: at a phase's start (grbl.on_homing_rate_set, just after the zeroing) each motor's frame is where
  it ended the last phase; while it moves it is at frame + sys.position; it stops where its switch is first seen (the
  homing loop locks the axis on that same reading, or for a squared pair disables that motor); a phase's end (the
  stepper reset) takes each motor's stop, or frame + position if it never stopped (a pull-off).

  Bench and sim builds only: `$MCS=TESTHOME=X-10,Y-12,Y2-12.04,Z-5` (any of them; =OFF) makes pretend homing switches
  at those positions in the frame the machine shows when the command is given. They count the stepper's own output
  pulses (hal.stepper.pulse_start, each motor of a squared pair apart: hal.stepper.disable_motors), independent of the
  position grblHAL zeroes, so the report is checked against something it does not use. `$MCS=TESTHOME` prints the
  counters against sys.position.
*/

#if N_AXIS > 6
#error "mc_home.c names six axes"
#endif

static const char hm_axis_name[] = "XYZABC";

// grbl.on_homing_rate_set's rate: a float on the A7's core (20260225), the per-axis rates on the sim's (20261107).
#if GRBL_BUILD >= 20261107
typedef coord_data_t *hm_rate_t;
#else
typedef float hm_rate_t;
#endif

// Steps, the pre-homing frame; A an axis's motor (or both of a ganged pair homed together), B a squared pair's second.
static struct {
    bool active;                    // a homing cycle (grbl.home_machine) runs
    bool approach, locate;          // its phase now moves toward the switches; is the final kind (locate)
    axes_signals_t phase_axes;      // the phase's axes (zeroed at its start)
    axes_signals_t squared;         // the cycle's auto-squared axis
    int32_t frame_a[N_AXIS], frame_b[N_AXIS];   // a moving motor is at frame + sys.position
    int32_t end_a[N_AXIS], end_b[N_AXIS];       // where each motor ended the last phase (or stood at the start)
    axes_signals_t stop_a, stop_b;              // motors stopped at their switch in this phase
    int32_t stopv_a[N_AXIS], stopv_b[N_AXIS];
    axes_signals_t got_a, got_b;    // locate trips recorded in this $H
    int32_t trip_a[N_AXIS], trip_b[N_AXIS];
    char last[120];
} hm;

#if MC_BENCH_WATCHDOG
static struct { char kind; uint8_t a, b; int32_t x, y, z; } hm_ev[48];     // for tests: the last homing's events
static uint8_t hm_nev;
static void hm_event (char kind, uint8_t a, uint8_t b, const int32_t *v)
{
    if(hm_nev < sizeof(hm_ev) / sizeof(hm_ev[0])) {
        hm_ev[hm_nev].kind = kind; hm_ev[hm_nev].a = a; hm_ev[hm_nev].b = b;
        hm_ev[hm_nev].x = v[0]; hm_ev[hm_nev].y = v[1]; hm_ev[hm_nev].z = v[2];
        hm_nev++;
    }
}
#define HM_EVENT(k, a, b, v) hm_event(k, a, b, v)
#else
#define HM_EVENT(k, a, b, v)
#endif

static home_machine_ptr hm_home_next;
static on_homing_rate_set_ptr hm_rate_next;
static on_homing_completed_ptr hm_done_next;
static home_get_state_ptr hm_get_next;
static void (*hm_reset_next)(void);

#if MC_BENCH_WATCHDOG
// The pretend switches: motor pulse counters (steps; A the axis's own motor, B the second of a squared pair).
static struct {
    volatile bool on;
    volatile int32_t cnt_a[N_AXIS], cnt_b[N_AXIS];
    volatile axes_signals_t off_a, off_b;   // motors disabled for squaring (disable_motors)
    axes_signals_t has_a, has_b;
    int32_t at_a[N_AXIS], at_b[N_AXIS];
    axes_signals_t above_a, above_b;        // the switch is above its position (the counter starts below it)
} ths;
static stepper_pulse_start_ptr ths_pulse_next;
static stepper_disable_motors_ptr ths_disable_next;

static void ths_pulse (stepper_t *stepper)
{
    if(stepper->step_out.mask) {
        uint_fast8_t idx = N_AXIS;
        do {
            idx--;
            if(stepper->step_out.mask & bit(idx)) {
                int32_t d = (stepper->dir_out.mask & bit(idx)) ? -1 : 1;
                if(!(ths.off_a.mask & bit(idx)))
                    ths.cnt_a[idx] += d;
                if(!(ths.off_b.mask & bit(idx)))
                    ths.cnt_b[idx] += d;
            }
        } while(idx);
    }
    ths_pulse_next(stepper);
}

static void ths_disable (axes_signals_t axes, squaring_mode_t mode)
{
    ths.off_a.mask = mode == SquaringMode_A ? axes.mask : 0;
    ths.off_b.mask = mode == SquaringMode_B ? axes.mask : 0;
    if(ths_disable_next)
        ths_disable_next(axes, mode);
}

static bool ths_tripped (int32_t cnt, int32_t at, bool above)
{
    return above ? cnt >= at : cnt <= at;
}
#endif

static home_signals_t hm_get_state (void)
{
    home_signals_t s = hm_get_next();

#if MC_BENCH_WATCHDOG
    if(ths.on) {
        s.a.mask = s.b.mask = 0;
        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
            if((ths.has_a.mask & bit(idx)) && ths_tripped(ths.cnt_a[idx], ths.at_a[idx], ths.above_a.mask & bit(idx)))
                s.a.mask |= bit(idx);
            if((ths.has_b.mask & bit(idx)) && ths_tripped(ths.cnt_b[idx], ths.at_b[idx], ths.above_b.mask & bit(idx)))
                s.b.mask |= bit(idx);
        }
    }
#endif
    if(hm.active && hm.approach) {
        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
            if(!(hm.phase_axes.mask & bit(idx)))
                continue;
            int32_t pos = sys.position[idx];
            bool sq = hm.squared.mask & bit(idx);
            bool ta = s.a.mask & bit(idx), tb = s.b.mask & bit(idx);
            // A squared pair's motors stop apart (the loop disables the one whose switch is seen); any other axis stops
            // whole on either switch (the loop merges them).
            bool new_a = !(hm.stop_a.mask & bit(idx)) && (sq ? ta : (ta || tb));
            bool new_b = !(hm.stop_b.mask & bit(idx)) && (sq ? tb : (ta || tb));
            if(new_a) {
                hm.stop_a.mask |= bit(idx);
                hm.stopv_a[idx] = hm.frame_a[idx] + pos;
            }
            if(new_b) {
                hm.stop_b.mask |= bit(idx);
                hm.stopv_b[idx] = hm.frame_b[idx] + pos;
            }
            if(hm.locate) {
                if(new_a && ta) {
                    hm.trip_a[idx] = hm.stopv_a[idx];
                    hm.got_a.mask |= bit(idx);
                }
                if(new_b && tb) {
                    hm.trip_b[idx] = hm.stopv_b[idx];
                    hm.got_b.mask |= bit(idx);
                }
            }
            if(new_a || new_b) {
                int32_t v[3] = { idx, new_a ? hm.stopv_a[idx] : 0, new_b ? hm.stopv_b[idx] : 0 };
                HM_EVENT('T', new_a, new_b, v);
            }
        }
    }

    return s;
}

// The homing switches' reader, wrapped when it is needed: grblHAL may set it after the plugins' init (grbllib.c wires
// the limit switches in when the homing switches are those).
static void hm_wrap_get_state (void)
{
    if(hal.homing.get_state && hal.homing.get_state != hm_get_state) {
        hm_get_next = hal.homing.get_state;
        hal.homing.get_state = hm_get_state;
    }
}

static bool hm_home (axes_signals_t cycle, axes_signals_t auto_square)
{
    hm_wrap_get_state();
    HM_EVENT('H', cycle.mask, auto_square.mask, sys.position);
    hm.active = true;
    hm.approach = hm.locate = false;
    hm.phase_axes.mask = 0;
    hm.squared = auto_square;
    for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
        hm.end_a[idx] = hm.end_b[idx] = sys.position[idx];
    bool ok = hm_home_next(cycle, auto_square);
    hm.active = false;

    return ok;
}

// A phase starts: its axes' positions were just zeroed; their frame takes the position they had (the last phase's end).
static void hm_rate_set (axes_signals_t axes, hm_rate_t rate, homing_mode_t mode)
{
    if(hm.active) {
        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
            if(axes.mask & bit(idx)) {
                hm.frame_a[idx] = hm.end_a[idx];
                hm.frame_b[idx] = hm.end_b[idx];
            }
        }
        hm.phase_axes = axes;
        HM_EVENT('P', axes.mask, mode, hm.frame_a);
        hm.approach = mode != HomingMode_Pulloff;
        hm.locate = mode == HomingMode_Locate;
        hm.stop_a.mask = hm.stop_b.mask = 0;
    }
    if(hm_rate_next)
        hm_rate_next(axes, rate, mode);
}

// A stepper reset: during homing, a phase's end (the steppers are killed where the switch was found).
static void hm_st_reset (void)
{
    if(hm.active && hm.phase_axes.mask) {
        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++) {
            if(hm.phase_axes.mask & bit(idx)) {
                hm.end_a[idx] = (hm.stop_a.mask & bit(idx)) ? hm.stopv_a[idx] : hm.frame_a[idx] + sys.position[idx];
                hm.end_b[idx] = (hm.stop_b.mask & bit(idx)) ? hm.stopv_b[idx] : hm.frame_b[idx] + sys.position[idx];
            }
        }
        HM_EVENT('R', 0, 0, hm.end_a);
    }
    if(hm_reset_next)
        hm_reset_next();
}

static void hm_done (axes_signals_t cycle, bool success)
{
    if(success && (hm.got_a.mask | hm.got_b.mask)) {
        char *p = hm.last, *end = hm.last + sizeof(hm.last) - 4;
        p += sprintf(p, "[MCHOME:");
        bool first = true;
        for(uint_fast8_t idx = 0; idx < N_AXIS && p < end - 24; idx++) {
            for(uint_fast8_t side = 0; side < 2; side++) {
                if(!((side ? hm.got_b.mask : hm.got_a.mask) & bit(idx)))
                    continue;
                int32_t t = side ? hm.trip_b[idx] : hm.trip_a[idx];
                p += sprintf(p, "%s%c%s=%s", first ? "" : "|", hm_axis_name[idx], side ? "2" : "",
                             mc_fstr((double)t / settings.axis[idx].steps_per_mm, 4));
                first = false;
            }
        }
        strcpy(p, "]");
        hal.stream.write_all(hm.last);
        hal.stream.write_all(ASCII_EOL);
    }
    hm.got_a.mask = hm.got_b.mask = 0;
    if(hm_done_next)
        hm_done_next(cycle, success);
}

// $MCS=HOME, TESTHOME: Status_OK when taken, Status_Unhandled when not ours.
static status_code_t mc_home_command (const char *arg)
{
    if(!strcmp(arg, "HOME")) {
        hal.stream.write(hm.last[0] ? hm.last : "[MCHOME:none]");
        hal.stream.write(ASCII_EOL);
        return Status_OK;
    }
#if MC_BENCH_WATCHDOG
    if(!strcmp(arg, "TESTHOME")) {
        char line[160], *p = line;
        p += sprintf(p, "[MCHOME:TEST|%s", ths.on ? "on" : "off");
        for(uint_fast8_t idx = 0; idx < N_AXIS && idx < 3; idx++)
            p += sprintf(p, "|%c=%ld,%ld,%ld", hm_axis_name[idx], (long)sys.position[idx], (long)ths.cnt_a[idx],
                         (long)ths.cnt_b[idx]);
        strcpy(p, "]" ASCII_EOL);
        hal.stream.write(line);
        for(uint_fast8_t i = 0; i < hm_nev; i++) {
            sprintf(line, "[MCHOME:EV|%c|%u|%u|%ld,%ld,%ld]" ASCII_EOL, hm_ev[i].kind, hm_ev[i].a, hm_ev[i].b,
                    (long)hm_ev[i].x, (long)hm_ev[i].y, (long)hm_ev[i].z);
            hal.stream.write(line);
        }
        return Status_OK;
    }
    if(!strncmp(arg, "TESTHOME=", 9)) {
        const char *a = arg + 9;
        if(!strcmp(a, "OFF")) {
            ths.on = false;
            return Status_OK;
        }
        if(!hal.stepper.pulse_start)
            return Status_InvalidStatement;
        ths.on = false;
        hm_nev = 0;
        ths.has_a.mask = ths.has_b.mask = 0;
        for(uint_fast8_t idx = 0; idx < N_AXIS; idx++)
            ths.cnt_a[idx] = ths.cnt_b[idx] = sys.position[idx];  // the pretend frame: the position shown now
        ths.off_a.mask = ths.off_b.mask = 0;
        while(*a) {
            const char *n = strchr(hm_axis_name, *a), *e;
            if(!n || !*a)
                return Status_InvalidStatement;
            uint_fast8_t idx = (uint_fast8_t)(n - hm_axis_name);
            if(idx >= N_AXIS)
                return Status_InvalidStatement;
            bool b = *++a == '2';
            if(b)
                a++;
            bool neg = *a == '-';
            float mm = number(a + neg, &e);
            if(e == a + neg)
                return Status_BadNumberFormat;
            int32_t at = (int32_t)lroundf((neg ? -mm : mm) * settings.axis[idx].steps_per_mm);
            if(b) {
                ths.has_b.mask |= bit(idx);
                ths.at_b[idx] = at;
                ths.above_b.mask = at > sys.position[idx] ? ths.above_b.mask | bit(idx) : ths.above_b.mask & ~bit(idx);
            } else {
                ths.has_a.mask |= bit(idx);
                ths.at_a[idx] = at;
                ths.above_a.mask = at > sys.position[idx] ? ths.above_a.mask | bit(idx) : ths.above_a.mask & ~bit(idx);
            }
            a = e;
            if(*a == ',')
                a++;
            else if(*a)
                return Status_InvalidStatement;
        }
        hm_wrap_get_state();
        // Wrapped each time: the driver sets its own pulse_start again when settings change ($22 among them).
        if(hal.stepper.pulse_start != ths_pulse) {
            ths_pulse_next = hal.stepper.pulse_start;
            hal.stepper.pulse_start = ths_pulse;
        }
        if(hal.stepper.disable_motors != ths_disable) {
            ths_disable_next = hal.stepper.disable_motors;
            hal.stepper.disable_motors = ths_disable;
        }
        ths.on = true;
        return Status_OK;
    }
#endif
    return Status_Unhandled;
}

// From mc_spool_init (after the adapter set st_backend.reset).
static void mc_home_init (void)
{
    hm_home_next = grbl.home_machine;
    grbl.home_machine = hm_home;
    hm_rate_next = grbl.on_homing_rate_set;
    grbl.on_homing_rate_set = hm_rate_set;
    hm_done_next = grbl.on_homing_completed;
    grbl.on_homing_completed = hm_done;
    hm_reset_next = st_backend.reset;
    st_backend.reset = hm_st_reset;
}
