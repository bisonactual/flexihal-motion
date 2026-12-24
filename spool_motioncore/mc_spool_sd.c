// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_spool_sd.c - the spool's SD card on the Flexi-HAL A7 (mc_spool_sd.h)

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).

  The port is on grblHAL's SPI1 (PB3/4/5, AF5, set up by the
  driver's spi_init for the W5500 and the SD card): bytes by register, 512-byte blocks by DMA2 streams 2 (RX) and 3
  (TX), channel 3, polled with no interrupt; the clock is set at every select, since the W5500 and FatFs set their
  own. Measured on the bench: single-sector writes only (a W5500 transaction inside a
  multi-block write makes the card drop it), 22.5 MHz (SPI1 / 4, the W5500's own clock).

  The region: a file the firmware makes on the card's FAT32 or exFAT file system, SPOOL.BIN ($789 MB; 0: as it is, or 256 by
  default), in one contiguous run (FatFs's f_expand: the clusters are reserved, nothing is written), and written
  here as raw sectors. At each start, and at each new job ($MCS=CLEAR), FatFs says where the file is and
  that it is still one run of the right size; writes stay inside it (sd_write_window). The file's last
  MCS_SD_GUARD_TAIL sectors are never written by the store: 64 of them carry stamps (the text and their index in the
  file), read at each start, so a card whose file system says one thing and whose sectors another is not written.
  When the file is made, the card is checked: MCS_SD_TEST_SECTORS single-sector writes and reads at the file's start,
  the longest busy time against what the spool's window rides out (MCS_SD_WARN_US), with the card's identity (CID).
  No room for the file: spool jobs are refused with a message; there is no fallback to writing through FatFs.
*/

#if MC_ADAPTER_ENABLE && MCS_STORE_SD

#include <stdio.h>
#include <string.h>

#include "driver.h"
#include "grbl/hal.h"
#include "grbl/report.h"
#include "sdcard/sdcard.h"

#include "sd_spi.h"
#include "mcs_store_sd.h"
#include "mc_spool_sd.h"

#ifndef MCS_SD_PATH
#define MCS_SD_PATH "/SPOOL.BIN"
#endif
#define MCS_SD_ATTRIBUTES (AM_RDO|AM_HID|AM_SYS)    // as the recorder's FLIGHT.DAT: not changed or removed by accident
#ifndef MCS_SD_GUARD_TAIL
#define MCS_SD_GUARD_TAIL 2048u     // the region's last sectors: never written by the store; 64 carry stamps
#endif
#ifndef MCS_SD_TEST_SECTORS
#define MCS_SD_TEST_SECTORS 256u    // the card check: sectors written and read back at the file's start
#endif
#ifndef MCS_SD_WARN_US
#define MCS_SD_WARN_US 100000u      // a busy time past this warns: the bench's card (A2, V30) peaked at 69 ms, ridden
#endif                              // out by the 8 KB window at dense-1k with no underrun
#ifndef MCS_SD_WINDOW
#define MCS_SD_WINDOW 128u          // records: 8 KB (covers the card's ~70 ms stalls)
#endif
#ifndef MCS_SD_QUEUE
#define MCS_SD_QUEUE 4u             // sector buffers for the writer: 2 KB
#endif
#ifndef MCS_SD_BR
#define MCS_SD_BR 1u                // SPI1 BR: /4, 22.5 MHz
#endif

#if !FF_USE_EXPAND || !FF_USE_FASTSEEK
#error "the spool file needs FatFs's f_expand and fast seek (FF_USE_EXPAND, FF_USE_FASTSEEK in FatFs/ffconf.h)"
#endif

#ifdef SD_CS_PORT
#define CS_PORT SD_CS_PORT
#define CS_PIN SD_CS_PIN
#else
#define CS_PORT GPIOA
#define CS_PIN 10
#endif

static const char stamp[] = "SPOOL-MOTIONCORE-REGION-1";    // under 64 bytes: the index follows at 64
_Static_assert(sizeof(stamp) - 1 < 64, "the stamp's text ends before its index");

/* ---- time: the cycle counter, extended (the foreground calls in far more often than it wraps) ---- */

static uint32_t us_now(void)
{
    static uint32_t last, us, frac;
    uint32_t c = DWT->CYCCNT, per_us = SystemCoreClock / 1000000u;
    uint32_t d = c - last + frac;
    last = c;
    us += d / per_us;
    frac = d % per_us;
    return us;
}

/* ---- the port ---- */

static uint32_t br_now = 7;
static volatile bool held;
static uint8_t ff = 0xFF, sink;

static inline void cs(bool low) { CS_PORT->BSRR = low ? (1u << (CS_PIN + 16)) : (1u << CS_PIN); }

#if MC_BENCH_WATCHDOG
static uint8_t pulled;                  // $MCS=TESTCARD: 1 the data line reads high, 2 low; the card is not selected
void mc_spool_sd_test_pull(int how) { pulled = (uint8_t)how; }
#else
#define pulled 0
#endif

static uint8_t xchg(uint8_t b)
{
    if (pulled)
        return pulled == 1 ? 0xFF : 0x00;
    while (!(SPI1->SR & SPI_SR_TXE)) {}
    *(volatile uint8_t *)&SPI1->DR = b;
    while (!(SPI1->SR & SPI_SR_RXNE)) {}
    return *(volatile uint8_t *)&SPI1->DR;
}

static void set_br(uint32_t br)
{
    if (((SPI1->CR1 & SPI_CR1_BR) >> SPI_CR1_BR_Pos) == br)
        return;
    while (SPI1->SR & SPI_SR_BSY) {}
    SPI1->CR1 &= ~SPI_CR1_SPE;
    SPI1->CR1 = (SPI1->CR1 & ~SPI_CR1_BR) | (br << SPI_CR1_BR_Pos);
    SPI1->CR1 |= SPI_CR1_SPE;
}

static void sel(bool on)
{
    if (on) {
        set_br(br_now);
        if (!pulled)
            cs(true);
    } else {
        while (SPI1->SR & SPI_SR_BSY) {}
        cs(false);
        xchg(0xFF);                     // the card lets go of MISO on a clock after CS rises
    }
}

static void clock_sel(bool fast)
{
    br_now = fast ? MCS_SD_BR : 7;
    set_br(br_now);
}

// DMA2 streams 2 and 3 (channel 3) are also grblHAL's: the driver's spi.c sets them up once (HAL_DMA_Init) for
// spi_read()/spi_write(), FatFs's block transfers, and each later transfer sets only the addresses and the count.
// So what was in their CR and FCR is kept here and put back after each of ours. Found on the A7: with
// CR left at 0 (channel 0), FatFs's next block read started a DMA the SPI could never trigger, and spi_read()
// waited for it forever ($FM, the card's mount, hung until the watchdog).
static struct { uint32_t cr2, fcr2, cr3, fcr3; } dma_kept;

static void dma(const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    (void)*(volatile uint8_t *)&SPI1->DR;
    dma_kept.cr2 = DMA2_Stream2->CR & ~DMA_SxCR_EN;
    dma_kept.fcr2 = DMA2_Stream2->FCR;
    dma_kept.cr3 = DMA2_Stream3->CR & ~DMA_SxCR_EN;
    dma_kept.fcr3 = DMA2_Stream3->FCR;
    DMA2_Stream2->CR = 0;
    DMA2_Stream3->CR = 0;
    while ((DMA2_Stream2->CR | DMA2_Stream3->CR) & DMA_SxCR_EN) {}
    DMA2->LIFCR = 0x3Du << 16 | 0x3Du << 22;
    DMA2_Stream2->PAR = (uint32_t)&SPI1->DR;
    DMA2_Stream2->M0AR = (uint32_t)(rx ? rx : &sink);
    DMA2_Stream2->NDTR = n;
    DMA2_Stream2->FCR = 0;
    DMA2_Stream2->CR = (3u << DMA_SxCR_CHSEL_Pos) | (rx ? DMA_SxCR_MINC : 0) | DMA_SxCR_PL_1;
    DMA2_Stream3->PAR = (uint32_t)&SPI1->DR;
    DMA2_Stream3->M0AR = (uint32_t)(tx ? tx : &ff);
    DMA2_Stream3->NDTR = n;
    DMA2_Stream3->FCR = 0;
    DMA2_Stream3->CR = (3u << DMA_SxCR_CHSEL_Pos) | (tx ? DMA_SxCR_MINC : 0) | DMA_SxCR_DIR_0 | DMA_SxCR_PL_1;
    DMA2_Stream2->CR |= DMA_SxCR_EN;
    DMA2_Stream3->CR |= DMA_SxCR_EN;
    SPI1->CR2 |= SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN;
}

static bool dma_busy(void)
{
    if (!(DMA2->LISR & DMA_LISR_TCIF2))
        return true;
    SPI1->CR2 &= ~(SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    DMA2_Stream2->CR = 0;
    DMA2_Stream3->CR = 0;
    DMA2->LIFCR = 0x3Du << 16 | 0x3Du << 22;
    DMA2_Stream2->FCR = dma_kept.fcr2;      // grblHAL's set-up back (dma_kept)
    DMA2_Stream3->FCR = dma_kept.fcr3;
    DMA2_Stream2->CR = dma_kept.cr2;
    DMA2_Stream3->CR = dma_kept.cr3;
    return false;
}

static bool take(void)
{
    held = true;                        // the others never hold the bus between calls (their calls run to the end)
    return true;
}

static void give(void) { held = false; }

static const sd_port_t port = { sel, xchg, dma, dma_busy, clock_sel, take, give, us_now };

bool spi_shared_bus_busy(void) { return held; }

static struct { uint32_t calls, waited, max_us, timeouts; } bw;   // the other SPI users' waits, for [MCSD]

void spi_shared_bus_wait(void)
{
    bw.calls++;
    if (!held)
        return;
    uint32_t t0 = us_now();
    bw.waited++;
    while (held && us_now() - t0 < 300000u)     // a read's data token: under 1 ms, at worst ~50 ms (1b)
        sd_poll();
    uint32_t us = us_now() - t0;
    if (us > bw.max_us)
        bw.max_us = us;
    if (held)
        bw.timeouts++;
}

/* ---- the card and the region ---- */

enum { Card_Off = 0, Card_Init, Card_File, Card_Guard, Card_Test, Card_Tail, Card_Up, Card_Failed };
static const char *const card_name[] = { "off", "starting", "finding its file", "checking region",
                                         "checking the card", "checking the job's records", "up", "failed" };

static struct {
    uint8_t state;
    uint32_t t_retry;
    uint32_t k;                         // guard, stamp, test: the next sector
    uint8_t buf[SD_SECTOR] __attribute__((aligned(4)));
    bool reading, writing;
    const char *why;
    uint32_t busy_max_us, busy_n, busy_ge_16ms;
    uint32_t lo, n;                     // the file's sectors on the card, from FatFs
    uint32_t file_mb;                   // its size when found or made
    bool made;                          // made at this start (the card check follows)
    bool proving;                       // the stamps were just written through FatFs: a raw read that misses them
                                        // means the map is wrong (nothing raw is written until it is proven)
    char guard_why[48];                 // the last guard miss: which sample, what was there
    uint32_t file_ms;                   // the blocking FatFs part: finding, making and mapping the file (the watchdog)
    char why_buf[112];
    bool kept;                          // this start takes a failed card back for the job stored on it
    uint32_t cid;                       // the card's CID, hashed, when the store last came up
    struct { uint32_t writes, reads, bad, busy_max_us, busy_ge_16ms, us; bool done, warn; } test;
} c;
static mcs_record_t win[MCS_SD_WINDOW] __attribute__((aligned(4)));
static uint8_t qmem[MCS_SD_QUEUE * SD_SECTOR] __attribute__((aligned(4)));

static void on_busy(uint32_t lba, uint32_t us, char what)
{
    (void)lba;
    (void)what;
    c.busy_n++;
    if (us > c.busy_max_us)
        c.busy_max_us = us;
    if (us >= 16000u)
        c.busy_ge_16ms++;
}

static uint32_t u32le(const uint8_t *p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }

static void fail(const char *why)
{
    c.why = why;
    c.state = Card_Failed;
    c.t_retry = us_now();
}

void mc_spool_sd_init(void)
{
#if MC_BENCH_WATCHDOG
    extern void mc_bench_init(void);    // mc_bench_a7.c: the bench's watchdog and fault record
    mc_bench_init();
#endif
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __HAL_RCC_DMA2_CLK_ENABLE();
    sd_attach(&port);
    sd_busy_hook = on_busy;
    sd_release_between_blocks(false);
    sd_write_window(0, 0);              // nothing until the region is confirmed
    memset(&c, 0, sizeof(c));
    c.state = Card_Off;
    c.t_retry = us_now() - 2000000u;
}

// The foreground's pauses during a spool job: the longest time between two passes of grblHAL's realtime loop
// (where motioncore re-plans and the spool reads its card), and how many reached 17 ms. The stepper's lead is
// 28-31 ms and a re-plan up to 11 ms: past ~17 ms motioncore slows the machine to stay safe.
static struct { uint32_t last, max_us, over_17ms, passes; bool on; } fg;

void mc_spool_sd_gauge(bool running)
{
    uint32_t now = us_now();
    if (!running) {
        fg.on = false;
        return;
    }
    if (fg.on) {
        uint32_t gap = now - fg.last;
        if (gap > fg.max_us)
            fg.max_us = gap;
        if (gap >= 17000u)
            fg.over_17ms++;
        fg.passes++;
    }
    fg.last = now;
    fg.on = true;
}

// What a pass of motioncore's foreground work is made of on a single core: new pieces taken from the reader (time, how
// many), then the ticks that fill the stepper's buffer (time, how many, the re-plans in them). The longest of each, the
// longest pass whole, and how many passes re-planned twice.
typedef struct { uint32_t feed_us, fed, run_us, ticks, replans; } pass_t;
static struct { pass_t feed, run, both; uint32_t two; } parts;

void mc_spool_sd_parts(uint32_t feed_us, uint32_t fed, uint32_t run_us, uint32_t ticks, uint32_t replans)
{
    pass_t p = { feed_us, fed, run_us, ticks, replans };

    if (feed_us > parts.feed.feed_us)
        parts.feed = p;
    if (run_us > parts.run.run_us)
        parts.run = p;
    if (feed_us + run_us > parts.both.feed_us + parts.both.run_us)
        parts.both = p;
    if (replans > 1)
        parts.two++;
}

void mc_spool_sd_parts_report(char *buf, int len)
{
    const pass_t *p[3] = { &parts.feed, &parts.run, &parts.both };
    static const char *const name[3] = { "feed", "run", "both" };
    int n = snprintf(buf, len, "[MCPASS:two_replans=%lu", (unsigned long)parts.two);

    for (int k = 0; k < 3 && n < len; k++)      // the pass with the longest feed, the longest run, the longest whole
        n += snprintf(buf + n, len - n, "|%s=%lu us %lu pieces, %lu us %lu ticks %lu replans", name[k],
                      (unsigned long)p[k]->feed_us, (unsigned long)p[k]->fed, (unsigned long)p[k]->run_us,
                      (unsigned long)p[k]->ticks, (unsigned long)p[k]->replans);
    if (n < len)
        snprintf(buf + n, len - n, "]");
}

void mc_spool_sd_gauge_reset(void)
{
    memset(&fg, 0, sizeof(fg));
    memset(&parts, 0, sizeof(parts));
}

// The same gauge while a probe move runs: on a single-core board
// motioncore fills the stepper from these passes, so a short probe lead (8 segments) holds only if they stay well
// under it. Each probe move's longest gap, the longest of all, and how many reached 4 and 8 ms.
static struct { uint32_t last, max_us, last_max_us, ge_4ms, ge_8ms, passes, moves; bool on; } pg;

void mc_spool_sd_probe_gauge(bool probing)
{
    uint32_t now = us_now();
    if (!probing) {
        pg.on = false;
        return;
    }
    if (pg.on) {
        uint32_t gap = now - pg.last;
        if (gap > pg.last_max_us)
            pg.last_max_us = gap;
        if (gap > pg.max_us)
            pg.max_us = gap;
        if (gap >= 4000u)
            pg.ge_4ms++;
        if (gap >= 8000u)
            pg.ge_8ms++;
        pg.passes++;
    } else {
        pg.moves++;
        pg.last_max_us = 0;
    }
    pg.last = now;
    pg.on = true;
}

void mc_spool_sd_probe_report(char *buf, int len)
{
    snprintf(buf, len, "[MCPROBE:moves=%lu|passes=%lu|gap_max_us=%lu|last_move_gap_max_us=%lu|gaps_ge_4ms=%lu|gaps_ge_8ms=%lu]",
             (unsigned long)pg.moves, (unsigned long)pg.passes, (unsigned long)pg.max_us, (unsigned long)pg.last_max_us,
             (unsigned long)pg.ge_4ms, (unsigned long)pg.ge_8ms);
}

// The watchdog's view (the recorder's watchdog, $793, 3-10 s, fed from grblHAL's realtime poll and its
// delay loop): the longest time between two of either, at all times, and how many passed 100 ms, 1 s and 3 s; the
// longest's uptime, to find what rthen. $MCS=GAUGE starts it again.
static struct { uint32_t last, max_us, max_at_ms, ge_100ms, ge_1s, ge_3s, passes; bool on; } wd;

void mc_spool_sd_wd_pass(void)
{
    uint32_t now = us_now();
    if (wd.on) {
        uint32_t gap = now - wd.last;
        if (gap > wd.max_us) {
            wd.max_us = gap;
            wd.max_at_ms = hal.get_elapsed_ticks();
        }
        wd.ge_100ms += gap >= 100000u;
        wd.ge_1s += gap >= 1000000u;
        wd.ge_3s += gap >= 3000000u;
        wd.passes++;
    }
    wd.last = now;
    wd.on = true;
}

void mc_spool_sd_wd_reset(void) { memset(&wd, 0, sizeof(wd)); }

void mc_spool_sd_wd_report(char *buf, int len)
{
    snprintf(buf, len, "[MCWD:gap_max_us=%lu|at_ms=%lu|ge_100ms=%lu|ge_1s=%lu|ge_3s=%lu|passes=%lu|now_ms=%lu]",
             (unsigned long)wd.max_us, (unsigned long)wd.max_at_ms, (unsigned long)wd.ge_100ms, (unsigned long)wd.ge_1s,
             (unsigned long)wd.ge_3s, (unsigned long)wd.passes, (unsigned long)hal.get_elapsed_ticks());
}

// Where a pass's time goes (the bench's breakdown, mc_bench_a7.c): the spool's realtime hook stamps its entry,
// the return of the hooks below it, and its exit.
static uint32_t st_enter, st_mid, st_exit;
void mc_spool_sd_stamp(int at)
{
    uint32_t now = us_now();
    if (at == 0)
        st_enter = now;
    else if (at == 1)
        st_mid = now;
    else
        st_exit = now;
}
void mc_spool_sd_stamps(uint32_t *enter, uint32_t *mid, uint32_t *exit_)
{
    *enter = st_enter;
    *mid = st_mid;
    *exit_ = st_exit;
}
uint32_t mc_spool_sd_us(void) { return us_now(); }

/* ---- the file: where FatFs put it, and that it is one run (blocking: at a start, or before a job, never in one) ---- */

extern uint16_t mc_spool_file_mb(void);     // $789 (mc_spool.c)

static uint32_t trace_sectors(void)        // the tick trace's share of the file, before the guard tail
{
    uint32_t usable = c.n > MCS_SD_GUARD_TAIL ? c.n - MCS_SD_GUARD_TAIL : 0, t = 65536u;   // 32 MB
    return usable / 4 < t ? usable / 4 : t;
}

static uint32_t sample_lba(uint32_t k)      // the 64 stamped sectors, spread over the tail
{
    return c.lo + c.n - MCS_SD_GUARD_TAIL + k * (MCS_SD_GUARD_TAIL / 64) + (k == 63 ? MCS_SD_GUARD_TAIL / 64 - 1 : 0);
}

// Where SPOOL.BIN is, if it is one contiguous run of *size bytes: its first sector, else 0 (why says what). *size 0: of
// any size a spool file can have (whole MB, 16 to 4095); *size is then the file's.
static uint32_t file_map(FATFS *fs, FSIZE_t *size, const char **why)
{
    FIL f;
    DWORD tbl[8];
    uint32_t lo = 0;

    if (f_open(&f, MCS_SD_PATH, FA_READ) != FR_OK) {
        *why = "no spool file";
        return 0;
    }
    FSIZE_t is = f_size(&f);
    if (!*size && !(is & 0xFFFFF) && (is >> 20) >= 16 && (is >> 20) <= 4095)
        *size = is;
    if (is != *size)
        *why = "the spool file is not the size set ($789)";
    else {
        f.cltbl = tbl;
        tbl[0] = sizeof(tbl) / sizeof(tbl[0]);
        FRESULT r = f_lseek(&f, CREATE_LINKMAP);   // the file's runs of clusters: one run is (count, start), 0
        if (r == FR_NOT_ENOUGH_CORE || (r == FR_OK && tbl[0] != 4))
            *why = "the spool file is in pieces";
        else if (r != FR_OK || tbl[2] < 2)
            *why = "the spool file's clusters could not be read";
        else
            lo = (uint32_t)(fs->database + (LBA_t)fs->csize * (tbl[2] - 2));
    }
    f_close(&f);
    return lo;
}

// Makes SPOOL.BIN: size bytes in one run, reserved, nothing written. False with why when the card has no such room.
static bool file_make(FSIZE_t size, const char **why)
{
    FIL f;
    f_chmod(MCS_SD_PATH, 0, MCS_SD_ATTRIBUTES);    // so an old one (another size, in pieces) can be replaced
    if (f_open(&f, MCS_SD_PATH, FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) {
        *why = "the spool file could not be made (is the card read-only or not FAT32/exFAT?)";
        return false;
    }
    FRESULT r = f_expand(&f, size, 1);
    f_close(&f);
    if (r != FR_OK) {
        DWORD free_cl = 0;
        FATFS *fs = NULL;
        f_unlink(MCS_SD_PATH);
        f_getfree("", &free_cl, &fs);
        if (r == FR_DENIED)
            snprintf(c.why_buf, sizeof(c.why_buf), "the SD card has no room for the spool: free %lu MB in one run or "
                     "format it (free %lu MB)", (unsigned long)(size >> 20),
                     fs ? (unsigned long)((uint64_t)free_cl * fs->csize / 2048u) : 0ul);
        else
            snprintf(c.why_buf, sizeof(c.why_buf), "the spool file could not be made (FatFs %d, type %d)", (int)r,
                     fs ? (int)fs->fs_type : -1);
        *why = c.why_buf;
        return false;
    }
    f_chmod(MCS_SD_PATH, MCS_SD_ATTRIBUTES, MCS_SD_ATTRIBUTES);
    return true;
}

static FSIZE_t file_size(void)
{
    return (FSIZE_t)mc_spool_file_mb() << 20;      // 0: the file as it is
}

// The file, found or made, and mapped: c.lo, c.n. False with the card failed.
static bool file_find(void)
{
    FATFS *fs = sdcard_getfs();
    const char *why = NULL;
    FSIZE_t size = file_size();
    uint32_t lo;

    c.made = false;
    if (!fs) {
        fail("no FAT32/exFAT file system on the card");
        return false;
    }
    if (!(lo = file_map(fs, &size, &why))) {
        if (!size)
            size = (FSIZE_t)256u << 20;
        if (!file_make(size, &why) || !(lo = file_map(fs, &size, &why))) {
            fail(why);
            return false;
        }
        c.made = true;
    }
    c.lo = lo;
    c.n = (uint32_t)(size / SD_SECTOR);
    c.file_mb = (uint32_t)(size >> 20);
    if ((uint64_t)c.lo + c.n > sd_sectors()) {
        fail("the spool file is past the card's end");
        return false;
    }
    return true;
}

// A new job ($MCS=CLEAR): the file is still where it was, the same size, one run. If not (deleted or remade on a PC,
// the card swapped, $789 changed), the card starts again: the job's lines are refused until it is up.
void mc_spool_sd_job_check(void)
{
    if (c.state != Card_Up)
        return;
    FATFS *fs = sdcard_getfs();
    const char *why = NULL;
    FSIZE_t size = file_size();
    uint32_t lo = fs ? file_map(fs, &size, &why) : 0;
    if (lo && lo == c.lo && size == (FSIZE_t)c.n * SD_SECTOR)
        return;
    sd_write_window(0, 0);
    c.state = Card_Off;
    c.t_retry = us_now() - 2000000u;
    report_message("Spool: the SD card's spool file changed, finding it again", Message_Warning);
}

static void stamp_fill(uint32_t lba)
{
    memset(c.buf, 0, sizeof(c.buf));
    memcpy(c.buf, stamp, sizeof(stamp) - 1);
    uint32_t i = lba - c.lo;
    c.buf[64] = (uint8_t)i;
    c.buf[65] = (uint8_t)(i >> 8);
    c.buf[66] = (uint8_t)(i >> 16);
    c.buf[67] = (uint8_t)(i >> 24);
}

// The 64 stamps written through FatFs (blocking, ~64 sector writes): inside the file whatever the map says, so the raw
// reads that follow prove the map before the store writes a raw sector.
static bool stamp_fatfs(void)
{
    FIL f;
    UINT put = 0;
    bool ok;

    f_chmod(MCS_SD_PATH, 0, AM_RDO);
    ok = f_open(&f, MCS_SD_PATH, FA_WRITE | FA_OPEN_EXISTING) == FR_OK;
    for (uint32_t k = 0; ok && k < 64; k++) {
        uint32_t lba = sample_lba(k);
        stamp_fill(lba);
        ok = f_lseek(&f, (FSIZE_t)(lba - c.lo) * SD_SECTOR) == FR_OK && f_write(&f, c.buf, SD_SECTOR, &put) == FR_OK &&
             put == SD_SECTOR;
    }
    ok = f_close(&f) == FR_OK && ok;
    f_chmod(MCS_SD_PATH, MCS_SD_ATTRIBUTES, MCS_SD_ATTRIBUTES);
    return ok;
}

// One raw sector operation at a time, between the foreground's other work: 1 = done, 0 = not yet, -1 = failed.
static int op_step(bool write, uint32_t lba)
{
    if (!c.reading && !c.writing) {
        if (write ? sd_start_write(lba, c.buf, 1) : sd_start_read(lba, c.buf, 1)) {
            c.writing = write;
            c.reading = !write;
        }
        return 0;
    }
    sd_poll();
    if (sd_running())
        return 0;
    c.reading = c.writing = false;
    return sd_error() == SD_OK ? 1 : -1;
}

static void cid_text(char *out, int len)
{
    const uint8_t *d = sd_cid();
    char name[6];
    for (int k = 0; k < 5; k++)
        name[k] = d[3 + k] >= 32 && d[3 + k] < 127 ? (char)d[3 + k] : '?';
    name[5] = '\0';
    unsigned year = 2000u + ((d[13] & 0x0F) << 4 | d[14] >> 4), month = d[14] & 0x0F;
    if (!d[0] && !d[3])
        snprintf(out, len, "unknown");
    else
        snprintf(out, len, "maker 0x%02X %c%c %s rev %u.%u made %u-%02u", d[0], d[1] >= 32 ? d[1] : '?',
                 d[2] >= 32 ? d[2] : '?', name, d[8] >> 4, d[8] & 0x0F, year, month);
}

static uint32_t cid_hash(void)
{
    const uint8_t *d = sd_cid();
    uint32_t h = 2166136261u;
    for (int k = 0; k < 16; k++)
        h = (h ^ d[k]) * 16777619u;
    return h;
}

// The card that failed with a job on it is up again: the same card, its file where it was? NULL, or why not.
static const char *job_card(void)
{
    if (cid_hash() != c.cid)
        return "this is another card: the job's card back, or $MCS=STOP";
    FATFS *fs = sdcard_getfs();
    const char *why = NULL;
    FSIZE_t size = (FSIZE_t)c.n * SD_SECTOR;
    if (fs && !fs->wflag)
        fs->winsect = (LBA_t)0 - 1;     // the sector FatFs remembers: read again, the card may have been in a PC
    if (!fs || file_map(fs, &size, &why) != c.lo)
        return "the job's spool file is not where it was on the card: $MCS=STOP";
    return NULL;
}

// The card stopped answering (the store tried it several times): closed for writes, started again from its power-up; a job
// on it pauses (mc_spool.c).
static void card_lost(void)
{
    sd_write_window(0, 0);
    snprintf(c.why_buf, sizeof(c.why_buf), "Spool: the SD card failed, it stopped answering (error %d, %lu in all)",
             (int)sd_error(), (unsigned long)mcs_sd_stats()->errors);
    fail(c.why_buf);
    report_message(c.why_buf, Message_Warning);
}

void mc_spool_sd_service(uint32_t read, bool keep, bool rest)
{
    // Not before start-up is finished: grblHAL runs the realtime loop while it prints, and when the stored settings can't
    // be read (another axis count's, say) it prints from settings_init(), before driver_setup() has switched SPI1 on:
    // xchg() then waited for good, the board hung at every start (found on the A7 with a 4-axis build).
    // $789, the file's size, isn't loaded yet either.
    if (!sys.driver_started)
        return;
    switch (c.state) {
    case Card_Off:
    case Card_Failed:
        if (us_now() - c.t_retry < 2000000u)
            return;                     // try again every 2 s (no card, or it failed)
        if (sd_start_init())
            c.state = Card_Init;
        return;

    case Card_Init:
        sd_poll();
        if (sd_running())
            return;
        if (sd_error() != SD_OK || !sd_up()) {
            fail("no card, or it did not start");
            return;
        }
        c.state = Card_File;
        return;

    case Card_File: {
        if ((c.kept = keep)) {
            const char *why;
            if (!rest)
                return;
            if ((why = job_card())) {
                fail(why);
                return;
            }
            c.state = Card_Guard;
            c.k = 0;
            c.reading = c.writing = false;
            return;
        }
        uint32_t t = us_now();
        bool ok = file_find() && (!c.made || stamp_fatfs());
        c.file_ms = (us_now() - t) / 1000u;
        if (!ok) {
            if (c.state != Card_Failed)
                fail("the spool file's stamps could not be written");
            return;
        }
        c.proving = c.made;
        c.state = Card_Guard;
        c.k = 0;
        c.reading = c.writing = false;
        return;
    }

    case Card_Guard: {
        // the 64 stamped sectors, read raw: one read at a time
        uint32_t lba = sample_lba(c.k);
        int r = op_step(false, lba);
        if (!r)
            return;
        if (r < 0 || memcmp(c.buf, stamp, sizeof(stamp) - 1) || u32le(c.buf + 64) != lba - c.lo) {
            snprintf(c.guard_why, sizeof(c.guard_why), "sample %lu: %s %lu", (unsigned long)c.k,
                     r < 0 ? "read error" : memcmp(c.buf, stamp, sizeof(stamp) - 1) ? "no stamp, index" : "index",
                     (unsigned long)u32le(c.buf + 64));
            if (c.kept) {
                fail("the spool file's stamps are gone from the card: $MCS=STOP");
                return;
            }
            if (c.proving) {
                // FatFs wrote them and the raw read does not find them: the map is wrong, nothing is written raw
                fail("the spool file's sectors are not where FatFs says: nothing written");
                return;
            }
            // a file of ours by name, place and size whose stamps are not there (an older firmware's, or written on
            // a PC): stamped afresh through FatFs, then proved, then the card checked
            if (!stamp_fatfs()) {
                fail("the spool file's stamps could not be written");
                return;
            }
            c.made = c.proving = true;
            c.k = 0;
            return;
        }
        if (++c.k < 64)
            return;
        if (c.kept) {
            c.state = Card_Tail;
            c.k = 0;
            return;
        }
        if (!c.made)
            goto up;
        // a new file, its map proven: the card check, raw, at the file's start
        sd_write_window(c.lo, c.n - MCS_SD_GUARD_TAIL);
        c.state = Card_Test;
        c.k = 0;
        memset(&c.test, 0, sizeof(c.test));
        c.test.us = us_now();
        c.busy_max_us = c.busy_ge_16ms = 0;
        return;
    }

    case Card_Test: {
        // MCS_SD_TEST_SECTORS written one at a time (the store's own pattern), then read back
        uint32_t k = c.k % MCS_SD_TEST_SECTORS, lba = c.lo + k;
        bool write = c.k < MCS_SD_TEST_SECTORS;
        if (write && !c.writing) {
            memset(c.buf, (int)(k * 37u), sizeof(c.buf));
            c.buf[0] = (uint8_t)k;
            c.buf[1] = (uint8_t)(k >> 8);
        }
        int r = op_step(write, lba);
        if (!r)
            return;
        if (r < 0)
            c.test.bad++;
        else if (write)
            c.test.writes++;
        else {
            c.test.reads++;
            if (c.buf[0] != (uint8_t)k || c.buf[1] != (uint8_t)(k >> 8) || c.buf[100] != (uint8_t)(k * 37u))
                c.test.bad++;
        }
        if (++c.k < 2 * MCS_SD_TEST_SECTORS)
            return;
        c.test.us = us_now() - c.test.us;
        c.test.busy_max_us = c.busy_max_us;
        c.test.busy_ge_16ms = c.busy_ge_16ms;
        c.test.done = true;
        c.test.warn = c.test.bad || c.test.busy_max_us > MCS_SD_WARN_US;
        if (c.test.bad) {
            fail("the SD card did not read back what was written: use another card");
            report_message("Spool: the SD card did not read back what was written, use another card", Message_Warning);
            return;
        }
        char id[64], msg[160];
        cid_text(id, sizeof(id));
        snprintf(msg, sizeof(msg), "Spool: SD card checked (%s): longest busy %lu ms%s", id,
                 (unsigned long)(c.test.busy_max_us / 1000u),
                 c.test.warn ? ", too slow for spool jobs: use an A1/A2 card of a known brand" : ", fine");
        report_message(msg, c.test.warn ? Message_Warning : Message_Info);
        goto up;
    }

    case Card_Tail: {
        // the last sectors the store wrote before the card failed, read back: a card losing its power can lose them,
        // and what
        // was there before (an older job's records) would pass every other check
        uint32_t lba;
        if (mcs_sd_tail_lba(c.k, &lba)) {
            int r = op_step(false, lba);
            if (!r)
                return;
            if (r < 0 || !mcs_sd_tail_ok(c.k, c.buf)) {
                fail(r < 0 ? "the job's last records could not be read back" :
                             "the card lost the job's last records: $MCS=STOP and send it again");
                return;
            }
            c.k++;
            return;
        }
        if (!keep)
            goto up;                    // the job was ended meanwhile: a fresh start
        sd_write_window(c.lo, c.n - MCS_SD_GUARD_TAIL);
        mcs_sd_recover(read);
        c.state = Card_Up;
        return;
    }

    case Card_Up:
        mcs_sd_service(read);
        if (mcs_sd_failed())
            card_lost();
        return;
    }
    return;

up: {
        c.cid = cid_hash();
        sd_write_window(c.lo, c.n - MCS_SD_GUARD_TAIL);
        mcs_sd_cfg_t cfg = {
            .lba0 = c.lo, .sectors = c.n - MCS_SD_GUARD_TAIL - trace_sectors(), .window = MCS_SD_WINDOW,
            .low = MCS_SD_WINDOW - 16,
            .queue = MCS_SD_QUEUE, .write_run = 1, .read_run = 2, .flush_ms = 20, .win_mem = win,
            .queue_mem = qmem, .now_us = us_now,
        };
        if (!mcs_sd_init(&cfg)) {
            fail("the store did not start");
            return;
        }
        c.state = Card_Up;
    }
}

// $MCS=CARDTEST: the card check again, with nothing stored (it writes over the file's start).
bool mc_spool_sd_card_test(void)
{
    if (c.state != Card_Up)
        return false;
    sd_write_window(c.lo, c.n - MCS_SD_GUARD_TAIL);
    c.state = Card_Test;
    c.k = 0;
    c.reading = c.writing = false;
    memset(&c.test, 0, sizeof(c.test));
    c.test.us = us_now();
    c.busy_max_us = c.busy_ge_16ms = 0;
    return true;
}

bool mc_spool_sd_ready(void) { return c.state == Card_Up; }

bool mc_spool_sd_can_take(void)
{
    return c.state == Card_Up &&
           mcs_sd_stats()->stored < (c.n - MCS_SD_GUARD_TAIL - trace_sectors()) * MCS_SD_PER_SECTOR;
}

// The tick trace's region : the spool file's last 32 MB before its guard (a
// quarter of a smaller file), inside the region raw writes are fenced to; the spool keeps the rest. 0: no card.
uint32_t mc_spool_sd_trace_region(uint32_t *lba0)
{
    if (c.state != Card_Up)
        return 0;
    *lba0 = c.lo + c.n - MCS_SD_GUARD_TAIL - trace_sectors();
    return trace_sectors();
}

void mc_spool_sd_report(char *buf, int len)
{
    const mcs_sd_stats_t *s = mcs_sd_stats();
    snprintf(buf, len, "[MCSD:card=%s%s%s|sectors=%lu|file_lba=%lu|file_mb=%lu|programmed=%lu|window=%lu|win_low=%lu"
             "|misses=%lu|writes=%lu|reads=%lu|errors=%lu|busy_max_us=%lu|busy_ge_16ms=%lu|bus_waits=%lu/%lu"
             "|bus_wait_max_us=%lu|bus_wait_timeouts=%lu|fg_gap_max_us=%lu|fg_gaps_ge_17ms=%lu|fg_passes=%lu]",
             card_name[c.state], c.why && c.state == Card_Failed ? ":" : "", c.why && c.state == Card_Failed ? c.why : "",
             (unsigned long)sd_sectors(), (unsigned long)c.lo, (unsigned long)c.file_mb, (unsigned long)s->programmed,
             (unsigned long)s->win_hi, (unsigned long)(s->win_low == UINT32_MAX ? 0 : s->win_low), (unsigned long)s->misses,
             (unsigned long)s->writes, (unsigned long)s->reads, (unsigned long)s->errors,
             (unsigned long)c.busy_max_us, (unsigned long)c.busy_ge_16ms, (unsigned long)bw.waited,
             (unsigned long)bw.calls, (unsigned long)bw.max_us, (unsigned long)bw.timeouts, (unsigned long)fg.max_us,
             (unsigned long)fg.over_17ms, (unsigned long)fg.passes);
}

// The USB interrupt's CPU time (stm32f4xx_it.c counts it): total, calls, the longest. Two reads give
// its share of the CPU between them, as NETCPU does for the network code.
static struct { uint64_t cyc; uint32_t calls, max_cyc; } usbcpu;

void mc_usb_irq_cycles (uint32_t c)
{
    usbcpu.cyc += c;
    usbcpu.calls++;
    if(c > usbcpu.max_cyc)
        usbcpu.max_cyc = c;
}

// $MCS=USBCPU
void mc_spool_sd_usb_cpu_report (void)
{
    char line[120];
    uint32_t mhz = SystemCoreClock / 1000000u;
    snprintf(line, sizeof(line), "[USBCPU:ms=%lu|us=%lu|irqs=%lu|max_us=%lu]\r\n", (unsigned long)hal.get_elapsed_ticks(),
             (unsigned long)(usbcpu.cyc / mhz), (unsigned long)usbcpu.calls, (unsigned long)(usbcpu.max_cyc / mhz));
    hal.stream.write(line);
}

// $MCS=SDMISS: the last window misses, oldest first, one line each.
void mc_spool_sd_miss_report(void)
{
    static const char *const op_name[] = { "none", "write", "partial", "read", "side" };
    const mcs_sd_stats_t *s = mcs_sd_stats();
    char line[200];
    uint32_t k = s->misses < MCS_SD_MISS_LOG ? s->misses : MCS_SD_MISS_LOG;
    for(uint32_t i = s->misses - k; i < s->misses; i++) {
        const mcs_sd_miss_t *m = &s->miss[i % MCS_SD_MISS_LOG];
        snprintf(line, sizeof(line), "[MCSDMISS:n=%lu|record=%lu|win_hi=%lu|stored=%lu|t_ms=%lu|op=%s|op_age_us=%lu"
                 "|last_op=%s|last_op_us=%lu]\r\n", (unsigned long)(i + 1), (unsigned long)m->record,
                 (unsigned long)m->win_hi, (unsigned long)m->stored, (unsigned long)(m->t_us / 1000u),
                 op_name[m->op < 5 ? m->op : 0], (unsigned long)m->op_age_us, op_name[m->last_op < 5 ? m->last_op : 0],
                 (unsigned long)m->last_op_us);
        hal.stream.write(line);
    }
}

void mc_spool_sd_card_report(char *buf, int len)
{
    char id[64];
    cid_text(id, sizeof(id));
    snprintf(buf, len, "[MCSDCARD:id=%s|made_file=%d|test=%s|test_writes=%lu|test_reads=%lu|test_bad=%lu"
             "|test_busy_max_us=%lu|test_busy_ge_16ms=%lu|test_ms=%lu|file_ms=%lu|guard=%s]", id, (int)c.made,
             !c.test.done ? "none" : c.test.warn ? "slow" : "fine", (unsigned long)c.test.writes,
             (unsigned long)c.test.reads, (unsigned long)c.test.bad, (unsigned long)c.test.busy_max_us,
             (unsigned long)c.test.busy_ge_16ms, (unsigned long)(c.test.us / 1000u), (unsigned long)c.file_ms,
             c.guard_why[0] ? c.guard_why : "ok");
}

#endif
