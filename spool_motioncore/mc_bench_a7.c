// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_bench_a7.c - bench-only help for the spare Flexi-HAL A7: a watchdog, a fault record and a stack gauge, so the
  board can be run, crashed, read and reflashed with nobody at its reset button

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).

  Only with MC_BENCH_WATCHDOG (a developer's build for a board on the bench). That build has none
  of the board's control inputs: it is not for a machine.

  - The independent watchdog (IWDG, 8 s) is fed from the realtime loop: a foreground hang resets the board.
  - A hard fault saves where it happened (stacked PC and LR, the fault status registers) in a RAM record that a
    reset keeps, and resets: into grblHAL again if the board had been up 10 s or more, else into the UF2
    bootloader (a fault at start-up would only repeat).
  - Three watchdog resets in a row that do not reach 20 s up (a hang at start-up, which the watchdog only repeats)
    also go to the UF2 bootloader. A start counts when the reset flags say watchdog, or say nothing at all (in
    case the bootloader clears them); a reset button or $UF2 start does not.
  - $I prints [MCBENCH:...]: the last fault, the reset cause, and how close the stack has come to the heap.
  - $MCTEST=FAULT and $MCTEST=HANG try the two paths; $MCTEST=TIMES reports where the foreground's time went
    during spool jobs (the longest pass outside the realtime chain, the chain, and its parts) and resets it.
  - A pretend surface for the probe input, the bench having no field side (its probe input reads triggered when the
    field side is unpowered): $MCTEST=SURFACE=Z<-5 makes the probe read touching while machine Z is at or below -5
    ($MCTEST=SURFACE=X>-50: at or above; any axis X, Y, Z), so a probing move meets a part's top or edge there;
    $MCTEST=SURFACE=OFF gives the input back. Probing away (G38.4/G38.5) sees the inverse, as with a real probe.
  - $MCTEST=NUDGE=X0.1 (any of X, Y, Z, mm): the next $MCS=RUN first moves the machine by that much, then checks the
    start as usual: a sender's spool written from where the machine was is then refused for real (the start check's
    silent rebuild, tested from the sender's side, which cannot jog between writing a spool and running it).

  The record is kept in the RTC's backup registers (BKP0R..BKP14R), which a reset leaves alone: no RAM does, as
  grblHAL's start-up fills the heap (its settings copy) before mc_bench_init can read it. The bootloader clears the
  reset flags, so the reset cause reads 0 here and a start is told from a watchdog reset only by the record.
*/

#include "driver.h"

#if MC_BENCH_WATCHDOG

#include <malloc.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#include "grbl/hal.h"
#include "grbl/planner.h"
#include "grbl/task.h"
#include "grbl/report.h"
#include "grbl/settings.h"
#include "grbl/system.h"

#define REC_MAGIC   0x4D434254u     // "MCBT"
#ifndef MC_BENCH_WATCHDOG_S
#define MC_BENCH_WATCHDOG_S 8u
#endif
#define PAINT       0xA5A5A5A5u

typedef struct {
    uint32_t magic;
    uint32_t faults;            // faults seen since the record was made
    uint32_t pc, lr, xpsr, cfsr, hfsr, mmfar, bfar, frame, up_ms;
    uint32_t r0, r1, r2, r3, r12;   // the stacked registers: what the faulting code was working on
    uint32_t fault_new;         // a fault since the last start, not yet read
    uint32_t starting;          // a start that has not yet reached 20 s up
    uint32_t short_starts;      // starts in a row that did not
    uint32_t check;             // the xor of the words above, with magic
} rec_t;

#define REC ((volatile rec_t *)&RTC->BKP0R)
#define REC_WORDS (sizeof(rec_t) / 4)

_Static_assert(sizeof(rec_t) <= 20 * 4, "the record must fit the 20 backup registers");

static void backup_writable (void)
{
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    (void)RCC->APB1ENR;
    PWR->CR |= PWR_CR_DBP;
}

static void rec_clear (void)
{
    for(uint32_t i = 0; i < REC_WORDS; i++)
        ((volatile uint32_t *)REC)[i] = 0;
    REC->magic = REC_MAGIC;
}

static rec_t seen;              // the record as it was at start-up
static uint32_t csr_at_start, paint_lo, paint_hi;
static bool marked_up;
static on_execute_realtime_ptr on_execute_realtime;
static on_report_options_ptr on_report_options;
static on_unknown_sys_command_ptr on_unknown_sys_command;

extern void *_sbrk (int incr);

static uint32_t rec_sum (volatile rec_t *r)
{
    uint32_t s = 0;
    for(const volatile uint32_t *w = &r->magic; w < &r->check; w++)
        s ^= *w;
    return s;
}

static void rec_seal (void) { REC->check = rec_sum(REC); }

static void to_uf2 (void)
{
    extern uint32_t _board_dfu_dbl_tap;
    _board_dfu_dbl_tap = 0xF01669EF;    // TinyUF2's DBL_TAP_MAGIC, as Expatria's $UF2 sets it
    NVIC_SystemReset();
}

__attribute__((used, noreturn)) void mc_bench_fault (uint32_t *frame)
{
    backup_writable();
    if(REC->magic != REC_MAGIC || REC->check != rec_sum(REC))
        rec_clear();
    REC->faults++;
    REC->fault_new = 1;
    REC->frame = (uint32_t)frame;
    REC->r0 = frame[0];
    REC->r1 = frame[1];
    REC->r2 = frame[2];
    REC->r3 = frame[3];
    REC->r12 = frame[4];
    REC->lr = frame[5];
    REC->pc = frame[6];
    REC->xpsr = frame[7];
    REC->cfsr = SCB->CFSR;
    REC->hfsr = SCB->HFSR;
    REC->mmfar = SCB->MMFAR;
    REC->bfar = SCB->BFAR;
    REC->up_ms = hal.get_elapsed_ticks ? hal.get_elapsed_ticks() : 0;
    rec_seal();
    __DSB();
    if(REC->up_ms < 10000u)
        to_uf2();
    NVIC_SystemReset();
    for(;;);
}

// Replaces the driver's (stm32f4xx_it.c, which leaves its own out under MC_BENCH_WATCHDOG): the stacked
// frame is on whichever stack was in use, as EXC_RETURN's bit 2 says.
__attribute__((naked)) void HardFault_Handler (void)
{
    __asm volatile(
        "tst lr, #4      \n"
        "ite eq          \n"
        "mrseq r0, msp   \n"
        "mrsne r0, psp   \n"
        "b mc_bench_fault\n");
}

static void feed (void) { IWDG->KR = 0xAAAA; }

// Where the foreground's time goes while a spool job runs (the pause gauge in [MCSD] says how long; this says
// where): a hook at the top of the realtime chain, put there once every plugin has started (the Flight Recorder,
// last to start, is otherwise first), times the whole chain and the time outside it (grblHAL's main loop: the
// stepper's segment preparation, where motioncore re-plans; G-code and command parsing; reports). With the spool
// hook's stamps (mc_spool_sd.c), the chain splits into the hooks above the spool's (the recorder), the spool's own
// step and the hooks below it. Maxima and counts of >= 5 ms, reset with $MCTEST=TIMES.
extern void mc_spool_sd_stamps (uint32_t *enter, uint32_t *mid, uint32_t *exit_);
extern uint32_t mc_spool_sd_us (void);
extern int mc_spool_job (uint32_t *executing, bool *complete);

enum { T_Outside = 0, T_Chain, T_Above, T_Below, T_Spool, T_N };
static const char *const t_name[T_N] = { "outside", "chain", "above", "below", "spool" };
static struct { uint32_t max_us[T_N], ge_5ms[T_N], at_ms[T_N]; uint32_t last_exit; bool on; } tm;
static on_execute_realtime_ptr outer_next;

static void t_note (int k, uint32_t us)
{
    if(us > tm.max_us[k]) {
        tm.max_us[k] = us;
        tm.at_ms[k] = hal.get_elapsed_ticks();
    }
    if(us >= 5000u)
        tm.ge_5ms[k]++;
}

static void outer_realtime (sys_state_t state)
{
    bool running = mc_spool_job(NULL, NULL) == 1;
    uint32_t t0 = mc_spool_sd_us();
    if(running && tm.on)
        t_note(T_Outside, t0 - tm.last_exit);
    outer_next(state);
    uint32_t t1 = mc_spool_sd_us(), e, m, x;
    if(running) {
        mc_spool_sd_stamps(&e, &m, &x);
        t_note(T_Chain, t1 - t0);
        if(e - t0 <= t1 - t0 && x - t0 <= t1 - t0) {      // the spool's hook ran inside this pass
            t_note(T_Above, (t1 - t0) - (x - e));
            t_note(T_Below, m - e);
            t_note(T_Spool, x - m);
        }
    }
    tm.last_exit = mc_spool_sd_us();
    tm.on = running;
}

// The pretend surface (probe records on the bench). Read from the stepper interrupt.
static struct {
    volatile bool on, above;
    volatile uint8_t axis;
    volatile int32_t at;            // steps
    volatile bool away;
} sf;
static probe_get_state_ptr sf_get_state_next;

float mc_bench_nudge[3];        // mm, the next $MCS=RUN moves by it first (mc_spool.c)
bool mc_bench_nudge_armed;

// A number by hand (not strtof: newlib's float parsing allocates on the heap, full on the A7). False: none there.
static bool bench_number (const char **at, float *out)
{
    const char *c = *at;
    bool neg = *c == '-', digits = false, point = false;
    float v = 0.0f, scale = 1.0f;

    if(neg || *c == '+')
        c++;
    for(; *c; c++) {
        if(*c == '.' && !point)
            point = true;
        else if(*c >= '0' && *c <= '9') {
            digits = true;
            if(point)
                v += (float)(*c - '0') * (scale *= 0.1f);
            else
                v = v * 10.0f + (float)(*c - '0');
        } else
            break;
    }
    *at = c;
    *out = neg ? -v : v;

    return digits;
}
static probe_configure_ptr sf_configure_next;

static probe_state_t sf_get_state (void)
{
    probe_state_t s = sf_get_state_next();

    if(sf.on) {
        int32_t p = sys.position[sf.axis];
        bool touching = sf.above ? p >= sf.at : p <= sf.at;
        s.connected = On;
        s.triggered = sf.away ? !touching : touching;
    }
    return s;
}

static void sf_configure (bool is_probe_away, bool probing)
{
    sf.away = is_probe_away;
    if(sf_configure_next)
        sf_configure_next(is_probe_away, probing);
}

static void outer_start (void *data)
{
    (void)data;
    outer_next = grbl.on_execute_realtime;
    grbl.on_execute_realtime = outer_realtime;
    // after the core's probe.c has installed its own (grblHAL's start-up)
    if(hal.probe.get_state) {
        sf_get_state_next = hal.probe.get_state;
        hal.probe.get_state = sf_get_state;
        sf_configure_next = hal.probe.configure;
        hal.probe.configure = sf_configure;
    }
}

static void bench_realtime (sys_state_t state)
{
    feed();
    if(!marked_up && hal.get_elapsed_ticks() >= 20000u) {
        marked_up = true;
        REC->starting = 0;
        REC->short_starts = 0;
        rec_seal();
    }
    on_execute_realtime(state);
}

// The deepest the stack has reached: the lowest painted word above the heap that is no longer paint.
static uint32_t stack_low (void)
{
    uint32_t lo = (uint32_t)_sbrk(0);
    if(lo < paint_lo)
        lo = paint_lo;
    lo = (lo + 3u) & ~3u;
    for(uint32_t a = lo; a < paint_hi; a += 4)
        if(*(volatile uint32_t *)a != PAINT)
            return a;
    return paint_hi;
}

extern uint32_t usb_tx_held, usb_tx_lost;       // usb_serial.c: lines kept while another was waiting; lines lost

static void bench_report_options (bool newopt)
{
    on_report_options(newopt);
    if(newopt)
        return;
    static char buf[560];
    struct mallinfo mi = mallinfo();
    uint32_t heap = (uint32_t)_sbrk(0), low = stack_low();
    snprintf(buf, sizeof(buf), "[MCBENCH:watchdog=%lus|reset_csr=0x%08lx|short_starts=%lu|faults=%lu|fault_new=%lu"
             "|pc=0x%08lx|lr=0x%08lx|xpsr=0x%08lx|cfsr=0x%08lx|hfsr=0x%08lx|mmfar=0x%08lx|bfar=0x%08lx|frame=0x%08lx"
             "|up_ms=%lu|heap_end=0x%08lx|stack_low=0x%08lx|stack_heap_gap=%lu|heap_in_use=%lu|heap_free=%lu"
             "|nvs_used=%lu|nvs_size=%lu|planner=%lux%lu|r0=0x%08lx|r1=0x%08lx|r2=0x%08lx|r3=0x%08lx|r12=0x%08lx|usb_held=%lu|usb_lost=%lu]",
             (unsigned long)MC_BENCH_WATCHDOG_S, (unsigned long)csr_at_start, (unsigned long)seen.short_starts, (unsigned long)seen.faults,
             (unsigned long)seen.fault_new, (unsigned long)seen.pc, (unsigned long)seen.lr, (unsigned long)seen.xpsr,
             (unsigned long)seen.cfsr, (unsigned long)seen.hfsr, (unsigned long)seen.mmfar, (unsigned long)seen.bfar,
             (unsigned long)seen.frame, (unsigned long)seen.up_ms, (unsigned long)heap, (unsigned long)low,
             (unsigned long)(low > heap ? low - heap : 0), (unsigned long)mi.uordblks, (unsigned long)mi.fordblks,
             (unsigned long)hal.nvs.size, (unsigned long)NVS_SIZE, (unsigned long)plan_get_buffer_size(),
             (unsigned long)sizeof(plan_block_t), (unsigned long)seen.r0, (unsigned long)seen.r1,
             (unsigned long)seen.r2, (unsigned long)seen.r3, (unsigned long)seen.r12,
             (unsigned long)usb_tx_held, (unsigned long)usb_tx_lost);
    hal.stream.write(buf);
    hal.stream.write(ASCII_EOL);
}

static status_code_t bench_command (sys_state_t state, char *line)
{
    if(!strcmp(line, "MCTEST=FAULT")) {
        hal.stream.write("[MSG:MCTEST: an undefined instruction]" ASCII_EOL);
        hal.delay_ms(50, NULL);
        __asm volatile("udf #0");       // a usage fault, which (not enabled on its own) becomes a hard fault
        return Status_OK;
    }
    if(!strcmp(line, "MCTEST=SETTINGS")) {
        // The lookup `$$` makes for each setting that comes in numbered sets (flags.increment, not an axis
        // setting), without the call through the result that faults when the lookup finds nothing.
        static char b[120];
        for(setting_details_t *d = settings_get_details(); d; d = d->next) {
            for(uint_fast16_t i = 0; i < d->n_settings; i++) {
                const setting_detail_t *st = &d->settings[i];
                if(!st->flags.increment || st->group == Group_Axis0)
                    continue;
                setting_details_t *set = NULL;
                const setting_detail_t *f = setting_get_details(st->id, &set);
                snprintf(b, sizeof(b), "[MCTEST:id=%u|group=%u|found=%d|same_list=%d|iterator=%d|available0=%d]" ASCII_EOL,
                         (unsigned)st->id, (unsigned)st->group, f != NULL, set == d, d->iterator != NULL,
                         st->is_available ? (int)st->is_available(st, 0) : -1);
                hal.stream.write(b);
            }
        }
        return Status_OK;
    }
    if(!strcmp(line, "MCTEST=TIMES")) {
        static char b[100];
        for(int k = 0; k < T_N; k++) {
            snprintf(b, sizeof(b), "[MCTIMES:%s|max_us=%lu|at_ms=%lu|ge_5ms=%lu]" ASCII_EOL, t_name[k],
                     (unsigned long)tm.max_us[k], (unsigned long)tm.at_ms[k], (unsigned long)tm.ge_5ms[k]);
            hal.stream.write(b);
        }
        memset(&tm, 0, sizeof(tm));
        return Status_OK;
    }
    if(!strncmp(line, "MCTEST=SURFACE=", 15)) {
        const char *a = line + 15;
        char *end;
        if(!strcmp(a, "OFF")) {
            sf.on = false;
            return Status_OK;
        }
        if(!sf_get_state_next || (a[0] != 'X' && a[0] != 'Y' && a[0] != 'Z') || (a[1] != '<' && a[1] != '>'))
            return Status_InvalidStatement;
        const char *c = a + 2;
        float mm;
        if(!bench_number(&c, &mm) || *c)
            return Status_BadNumberFormat;
        (void)end;
        sf.on = false;
        sf.axis = (uint8_t)(a[0] - 'X');
        sf.above = a[1] == '>';
        sf.at = (int32_t)lroundf(mm * settings.axis[sf.axis].steps_per_mm);
        sf.on = true;
        return Status_OK;
    }
    if(!strncmp(line, "MCTEST=NUDGE=", 13)) {
        const char *c = line + 13;
        float v[3] = { 0.0f, 0.0f, 0.0f };
        while(*c) {
            int idx = *c == 'X' ? 0 : *c == 'Y' ? 1 : *c == 'Z' ? 2 : -1;
            c++;
            if(idx < 0 || !bench_number(&c, &v[idx]))
                return Status_BadNumberFormat;
        }
        memcpy(mc_bench_nudge, v, sizeof(v));
        mc_bench_nudge_armed = true;
        return Status_OK;
    }
    if(!strcmp(line, "MCTEST=HANG")) {
        hal.stream.write("[MSG:MCTEST: spinning without feeding the watchdog]" ASCII_EOL);
        hal.delay_ms(50, NULL);
        for(;;);
    }
    return on_unknown_sys_command ? on_unknown_sys_command(state, line) : Status_Unhandled;
}

void mc_bench_init (void)
{
    csr_at_start = RCC->CSR;
    RCC->CSR |= RCC_CSR_RMVF;           // so the next start's flags are that start's own

    backup_writable();
    if(REC->magic == REC_MAGIC && REC->check == rec_sum(REC)) {
        for(uint32_t i = 0; i < REC_WORDS; i++)
            ((uint32_t *)&seen)[i] = ((volatile uint32_t *)REC)[i];
    } else
        rec_clear();
    const uint32_t flags = RCC_CSR_BORRSTF | RCC_CSR_PINRSTF | RCC_CSR_PORRSTF | RCC_CSR_SFTRSTF | RCC_CSR_IWDGRSTF
                           | RCC_CSR_WWDGRSTF | RCC_CSR_LPWRRSTF;
    bool by_watchdog = (csr_at_start & RCC_CSR_IWDGRSTF) || !(csr_at_start & flags);
    REC->short_starts = REC->starting && by_watchdog ? REC->short_starts + 1 : 0;
    REC->starting = 1;
    REC->fault_new = 0;
    rec_seal();
    seen.short_starts = REC->short_starts;
    if(REC->short_starts >= 3) {
        REC->short_starts = 0;
        REC->starting = 0;
        rec_seal();
        to_uf2();
    }

    // Paint the gap between the heap and the stack, but not the stack in use.
    uint32_t sp;
    __asm volatile("mov %0, sp" : "=r"(sp));
    paint_lo = ((uint32_t)_sbrk(0) + 64u + 3u) & ~3u;
    paint_hi = (sp - 512u) & ~3u;
    for(uint32_t a = paint_lo; a < paint_hi; a += 4)
        *(volatile uint32_t *)a = PAINT;

    // The watchdog: LSI 32 kHz / 256 = 125 Hz (8 ms a count), MC_BENCH_WATCHDOG_S seconds (at most 32).
    IWDG->KR = 0xCCCC;
    IWDG->KR = 0x5555;
    IWDG->PR = 6;
    IWDG->RLR = MC_BENCH_WATCHDOG_S * 125u > 4095u ? 4095u : MC_BENCH_WATCHDOG_S * 125u;
    while(IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU));
    feed();

    on_execute_realtime = grbl.on_execute_realtime;
    grbl.on_execute_realtime = bench_realtime;
    on_report_options = grbl.on_report_options;
    grbl.on_report_options = bench_report_options;
    on_unknown_sys_command = grbl.on_unknown_sys_command;
    grbl.on_unknown_sys_command = bench_command;

    task_run_on_startup(outer_start, NULL);     // after every plugin's init: the top of the realtime chain
}

#endif

// Aux output 0's pin as driven (the A7: AUXOUTPUT0, PB13), for the tick trace's output events (mc_trace.c).
bool mc_bench_out0 (void)
{
    return !!(GPIOB->ODR & (1u << 13));
}
