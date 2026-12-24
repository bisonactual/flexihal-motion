// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mcs_store_sd.c - the spool's store on an SD card (mcs_store_sd.h)

  Part of spool-motioncore.
*/

#include "mcs_store_sd.h"
#include "sd_spi.h"

#include <string.h>

enum { OP_NONE = 0, OP_WRITE, OP_PARTIAL, OP_READ, OP_SIDE };

static struct {
    mcs_sd_cfg_t c;
    mcs_sd_stats_t st;
    uint32_t w_sector;          /* oldest sector not yet on the card in full: the queue holds w_sector.. */
    uint32_t t_partial;         /* when the partial sector last got a record the card hasn't got */
    bool partial_pending, end;
    uint8_t op;
    uint32_t op_sector, op_n, op_valid;     /* what is in flight; op_valid: records it makes good */
    uint32_t op_t0, last_op_us;             /* when it started; how long the last one took */
    uint8_t last_op;
    uint32_t last_miss;
    bool up;
    uint32_t fails, t_fail0, t_fail;        /* failures in a row: how many, the first one's start, the last one's end */
    uint32_t tail[MCS_SD_TAIL];             /* the records' CRCs summed, of the last sectors written (sector % MCS_SD_TAIL) */
    /* A second stream of whole sectors (the tick trace), written only when the spool has nothing waiting */
    bool (*side_next)(uint32_t *lba, const uint8_t **buf);
    void (*side_done)(bool ok);
} s;

void mcs_sd_side(bool (*next)(uint32_t *lba, const uint8_t **buf), void (*done)(bool ok))
{
    s.side_next = next;
    s.side_done = done;
}

#define PER MCS_SD_PER_SECTOR

static uint8_t *qbuf(uint32_t sector) { return s.c.queue_mem + (sector % s.c.queue) * SD_SECTOR; }

bool mcs_sd_init(const mcs_sd_cfg_t *cfg)
{
    if (!sd_up() || cfg->window % PER || cfg->window < 2 * PER || !cfg->queue || cfg->lba0 + cfg->sectors > sd_sectors())
        return false;
    s.c = *cfg;
    if (!s.c.write_run) s.c.write_run = 1;
    if (!s.c.read_run) s.c.read_run = 1;
    s.up = true;
    mcs_sd_clear();
    return true;
}

void mcs_sd_clear(void)
{
    while (sd_running())                /* let what the store started finish (start of a job only) */
        sd_poll();
    memset(&s.st, 0, sizeof(s.st));
    s.st.win_low = UINT32_MAX;
    s.w_sector = 0;
    s.partial_pending = false;
    s.end = false;
    s.op = OP_NONE;
    s.last_miss = UINT32_MAX;
    s.fails = 0;
}

uint32_t mcs_sd_room(void)
{
    if (!s.up)
        return 0;
    uint32_t used = s.st.stored / PER - s.w_sector;    /* full sectors waiting */
    if (used >= s.c.queue)
        return 0;
    uint32_t room = (s.c.queue - used) * PER - s.st.stored % PER;
    uint32_t cap = s.c.sectors * PER - s.st.stored;
    return room < cap ? room : cap;
}

bool mcs_sd_put(const mcs_record_t *r)
{
    if (!mcs_sd_room()) {
        s.st.put_full++;
        return false;
    }
    uint32_t i = s.st.stored, sec = i / PER;
    uint8_t *b = qbuf(sec);
    if (i % PER == 0)
        memset(b, 0, SD_SECTOR);
    memcpy(b + (i % PER) * MCS_RECORD_SIZE, r, MCS_RECORD_SIZE);
    s.st.stored++;
    if (s.st.stored % PER) {
        if (!s.partial_pending)
            s.t_partial = s.c.now_us();
        s.partial_pending = true;
    } else
        s.partial_pending = false;      /* it is full now: it goes as a full sector */
    return true;
}

void mcs_sd_end(void) { s.end = true; }

bool mcs_sd_get(uint32_t i, mcs_record_t *r)
{
    if (i < s.st.win_hi && s.st.win_hi - i <= s.c.window) {
        memcpy(r, &s.c.win_mem[i % s.c.window], MCS_RECORD_SIZE);
        return true;
    }
    if (i < s.st.stored && i != s.last_miss) {
        mcs_sd_miss_t *m = &s.st.miss[s.st.misses % MCS_SD_MISS_LOG];
        m->record = i;
        m->win_hi = s.st.win_hi;
        m->stored = s.st.stored;
        m->t_us = s.c.now_us();
        m->op = (uint8_t)s.op;
        m->op_age_us = s.op != OP_NONE ? m->t_us - s.op_t0 : 0;
        m->last_op = s.last_op;
        m->last_op_us = s.last_op_us;
        s.st.misses++;
        s.last_miss = i;
    }
    return false;
}

/* ---- the card ---- */

static void op_finished(void);

/* A pause rewinds the reader to a record the window may have dropped: let a card operation in flight finish (a read
   lands in the window), then refill the window from record i's sector. Called at rest. */
void mcs_sd_seek(uint32_t i)
{
    if (!s.up)
        return;
    while (s.op != OP_NONE && sd_running())
        sd_poll();
    if (s.op != OP_NONE)
        op_finished();
    /* only now is the window what it says: a read that has just landed took the place of older records, and one that
       failed may have left anything there */
    if (!s.fails && i < s.st.win_hi && s.st.win_hi - i <= s.c.window)
        return;
    s.st.win_hi = (i / PER) * PER;
    s.st.seeks++;
}

/* the CRCs of a sector's first n records, summed */
static uint32_t sector_sum(const uint8_t *b, uint32_t n)
{
    uint32_t sum = 0;
    for (uint32_t k = 0; k < n; k++)
        sum = sum * 31u + ((const mcs_record_t *)(const void *)(b + k * MCS_RECORD_SIZE))->crc;
    return sum;
}

static void op_finished(void)
{
    s.last_op = (uint8_t)s.op;
    s.last_op_us = s.c.now_us() - s.op_t0;
    if (sd_error() == SD_OK)
        s.fails = 0;
    else {
        if (!s.fails++)
            s.t_fail0 = s.op_t0;
        s.t_fail = s.c.now_us();
    }
    if (s.op == OP_SIDE) {
        s.op = OP_NONE;
        if (s.side_done)
            s.side_done(sd_error() == SD_OK);
        return;
    }
    if (sd_error() != SD_OK) {
        s.st.errors++;              /* chosen again next time */
        if (s.op == OP_PARTIAL && s.st.stored % PER)
            s.partial_pending = true;
        s.op = OP_NONE;
        return;
    }
    switch (s.op) {
    case OP_WRITE:
        s.st.writes++;
        s.st.write_sectors += s.op_n;
        if (s.op_sector < s.w_sector)
            break;
        for (uint32_t k = s.op_sector; k < s.op_sector + s.op_n; k++)
            s.tail[k % MCS_SD_TAIL] = sector_sum(qbuf(k), PER);
        s.w_sector = s.op_sector + s.op_n;
        if (s.st.programmed < s.w_sector * PER)
            s.st.programmed = s.w_sector * PER;
        break;
    case OP_PARTIAL:
        s.st.writes++;
        s.st.write_sectors++;
        s.st.flushes++;
        if (s.op_valid > s.st.programmed) {
            s.st.programmed = s.op_valid;
            s.tail[s.op_sector % MCS_SD_TAIL] = sector_sum(qbuf(s.op_sector), s.op_valid - s.op_sector * PER);
        }
        break;
    case OP_READ:
        s.st.reads++;
        s.st.read_sectors += s.op_n;
        if (s.op_valid > s.st.win_hi)
            s.st.win_hi = s.op_valid;
        break;
    }
    s.op = OP_NONE;
}

/* the next run of sectors the window can take, from win_hi: true and *first, *n if any */
static bool window_run(uint32_t read, uint32_t *first, uint32_t *n)
{
    if (s.st.programmed <= s.st.win_hi)
        return false;                           /* nothing on the card the window hasn't got */
    uint32_t sec = s.st.win_hi / PER, k = 0, slots = s.c.window / PER;
    while (k < s.c.read_run) {
        uint32_t end = (sec + k + 1) * PER;     /* record after this sector */
        if (end > read + s.c.window)            /* would overwrite records not read yet */
            break;
        if ((sec + k) * PER >= s.st.programmed)
            break;
        k++;
        if ((sec + k) % slots == 0)             /* the window's end: no wrapping inside one read */
            break;
    }
    if (!k)
        return false;
    *first = sec;
    *n = k;
    return true;
}

static bool start_read(uint32_t first, uint32_t n)
{
    uint32_t valid = (first + n) * PER;
    if (valid > s.st.programmed)
        valid = s.st.programmed;
    uint8_t *dst = (uint8_t *)&s.c.win_mem[(first * PER) % s.c.window];
    if (!sd_start_read(s.c.lba0 + first, dst, n))
        return false;
    s.op = OP_READ;
    s.op_t0 = s.c.now_us();
    s.op_sector = first;
    s.op_n = n;
    s.op_valid = valid;
    return true;
}

void mcs_sd_service(uint32_t read)
{
    if (!s.up)
        return;
    if (s.st.stored > s.st.win_hi && s.st.win_hi >= read && s.st.win_hi - read < s.st.win_low)
        s.st.win_low = s.st.win_hi - read;

    sd_poll();
    if (s.op != OP_NONE) {
        if (sd_running())
            return;
        op_finished();
    }
    if (s.fails && (mcs_sd_failed() || s.c.now_us() - s.t_fail < MCS_SD_RETRY_MS * 1000u))
        return;

    uint32_t first, n;
    bool can_read = window_run(read, &first, &n);
    uint32_t ahead = s.st.win_hi > read ? s.st.win_hi - read : 0;

    /* 1. the window, when it is low */
    if (can_read && ahead < s.c.low) {
        start_read(first, n);
        return;
    }
    /* 2. full sectors waiting */
    uint32_t full = s.st.stored / PER;
    if (full > s.w_sector) {
        uint32_t k = full - s.w_sector;
        if (k > s.c.write_run)
            k = s.c.write_run;
        uint32_t room = s.c.queue - s.w_sector % s.c.queue;      /* contiguous in the queue */
        if (k > room)
            k = room;
        if (s.st.programmed > s.w_sector * PER)
            s.st.rewrites++;                    /* it went out partial before */
        if (sd_start_write(s.c.lba0 + s.w_sector, qbuf(s.w_sector), k)) {
            s.op = OP_WRITE;
            s.op_t0 = s.c.now_us();
            s.op_sector = s.w_sector;
            s.op_n = k;
        }
        return;
    }
    /* 3. the partial sector, when due */
    if (s.partial_pending && s.st.programmed < s.st.stored &&
        (s.end || s.c.now_us() - s.t_partial >= s.c.flush_ms * 1000u)) {
        uint32_t sec = s.st.stored / PER;
        if (sd_start_write(s.c.lba0 + sec, qbuf(sec), 1)) {
            s.op = OP_PARTIAL;
            s.op_t0 = s.c.now_us();
            s.op_sector = sec;
            s.op_n = 1;
            s.op_valid = s.st.stored;
            s.partial_pending = false;
        }
        return;
    }
    /* 4. the side stream (the tick trace): one sector, when the spool has nothing waiting but the window's top-up */
    {
        uint32_t lba;
        const uint8_t *buf;
        if (s.side_next && s.side_next(&lba, &buf)) {
            if (sd_start_write(lba, buf, 1)) {
                s.op = OP_SIDE;
                s.op_t0 = s.c.now_us();
            } else if (s.side_done)
                s.side_done(false);
            return;
        }
    }
    /* 5. the window, up to full */
    if (can_read)
        start_read(first, n);
}

bool mcs_sd_failed(void)
{
    return s.fails >= MCS_SD_FAILS || (s.fails && s.t_fail - s.t_fail0 >= MCS_SD_FAIL_US);
}

bool mcs_sd_tail_lba(uint32_t k, uint32_t *lba)
{
    uint32_t n = (s.st.programmed + PER - 1) / PER;     /* sectors written, the last maybe in part */
    if (k >= MCS_SD_TAIL || k >= n)
        return false;
    *lba = s.c.lba0 + n - 1 - k;
    return true;
}

bool mcs_sd_tail_ok(uint32_t k, const uint8_t *sector)
{
    uint32_t sec = (s.st.programmed + PER - 1) / PER - 1 - k, n = s.st.programmed - sec * PER;
    return sector_sum(sector, n < PER ? n : PER) == s.tail[sec % MCS_SD_TAIL];
}

void mcs_sd_recover(uint32_t read)
{
    s.fails = 0;
    s.st.win_hi = (read / PER) * PER;       /* the window again from the card */
}

const mcs_sd_stats_t *mcs_sd_stats(void) { return &s.st; }
