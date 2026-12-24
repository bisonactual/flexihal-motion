// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

// Programs for a control that does the 5-axis maths itself: this board never does, the PC does. It
// refuses their codes from any sender, in words, and then every G-code line until a reset: a program
// that went on without them would cut in the wrong place. Part of mc_spool.c.
//
// Off by default (MC_REFUSE_SETUP=1 builds it): the sender is the better place to catch them.

#include "grbl/errors.h"

typedef bool (*gc_g_check_ptr)(int32_t number, uint_fast16_t hundredths);
extern gc_g_check_ptr gc_g_check;               // grbl/gcode.c

#define REFUSE_AGAIN 2000u                      // ms: the reason is given again after a pause, not for each line of a file
                                                // (lines right after an error don't get here: grblHAL refuses them
                                                // itself until a $ line)

static on_reset_ptr refuse_next_reset;
static uint32_t refuse_ms;
static char refuse_code[8];

static void refuse_say (void)
{
    char text[88];

    snprintf(text, sizeof(text), "%s: Unsupported setup, ensure you are using BearCAM with this firmware", refuse_code);
    report_message(text, Message_Plain);
    refuse_ms = hal.get_elapsed_ticks();
}

// grblHAL's parser asks at the start of a block (number -1) and at each G word; false: error:20. A spool job's own
// blocks and
// tool change macros go on: a code typed during a job is refused by itself, and stops nothing.
static bool refuse_check (int32_t number, uint_fast16_t hundredths)
{
    if(number < 0) {
        if(!mcs_refused_setup || mcs.phase == Mcs_Run)
            return true;
        if(hal.get_elapsed_ticks() - refuse_ms >= REFUSE_AGAIN)
            refuse_say();
        refuse_ms = hal.get_elapsed_ticks();
        return false;
    }

    switch(number * 100 + (int32_t)hundredths) {
        case 6820: case 5310: case 4340: case 4350:                 // Fanuc's: tilted plane, turn to it, tool tip control
            snprintf(refuse_code, sizeof(refuse_code), "G%ld.%u", (long)number, (unsigned)(hundredths / 10));
            break;
        case 26800: case 25400: case 23400:                         // Haas's
            snprintf(refuse_code, sizeof(refuse_code), "G%ld", (long)number);
            break;
        default:
            return true;
    }
    refuse_say();
    mcs_refused_setup = mcs.phase != Mcs_Run;

    return false;
}

static void refuse_on_reset (void)
{
    mcs_refused_setup = false;
    if(refuse_next_reset)
        refuse_next_reset();
}

static void mc_refuse_init (void)
{
    gc_g_check = refuse_check;
    refuse_next_reset = grbl.on_reset;
    grbl.on_reset = refuse_on_reset;
}
