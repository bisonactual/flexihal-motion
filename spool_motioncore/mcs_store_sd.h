// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mcs_store_sd.h - the spool's store on an SD card: FIX64 records in a raw-sector region, read back through a
  RAM window

  Part of spool-motioncore. Its calls are mc_spool.c's store_put / store_get / store_clear / store_service.

  Record i (seq i + 1) lives in sector lba0 + i / 8, slot i % 8. The writer appends into a queue of sector
  buffers; full sectors are written in runs (one CMD24, or a CMD25 of several); a sector still filling is written
  when the writer has nothing else and the sector has waited flush_ms (and at the end of a job), and written again
  as it fills. The reader sees only the RAM window: the records from where it reads to window records ahead,
  refilled from the card by sector reads. Every card operation goes through sd_spi.c, which never waits: the
  store moves on only in mcs_sd_service(), from the main loop.

  The order of work when the card is free: the window first when it holds fewer than low records ahead of the
  reader; then queued full sectors; then the partial sector if due; then the window up to full.
*/

#ifndef MCS_STORE_SD_H
#define MCS_STORE_SD_H

#include <stdbool.h>
#include <stdint.h>

#include "spool_fmt.h"

#define MCS_SD_PER_SECTOR 8u            /* 64-byte records in a 512-byte sector */

typedef struct {
    uint32_t lba0, sectors;             /* the region on the card */
    uint32_t window;                    /* records in the RAM window, a multiple of 8 */
    uint32_t low;                       /* refill first below this many records ahead of the reader */
    uint32_t queue;                     /* sector buffers for the writer */
    uint32_t write_run;                 /* most full sectors in one write command */
    uint32_t read_run;                  /* most sectors in one read command */
    uint32_t flush_ms;                  /* a partial sector waits this long for more records */
    mcs_record_t *win_mem;              /* window records of RAM */
    uint8_t *queue_mem;                 /* queue * 512 bytes */
    uint32_t (*now_us)(void);
} mcs_sd_cfg_t;

/* a window miss, as it happened (the last MCS_SD_MISS_LOG): what the card was doing */
#define MCS_SD_MISS_LOG 8
typedef struct {
    uint32_t record, win_hi, stored, t_us;
    uint32_t op_age_us;                 /* how long the operation in flight had run (0: none) */
    uint32_t last_op_us;                /* how long the last finished one took */
    uint8_t op, last_op;                /* 0 none, 1 write, 2 partial, 3 read, 4 side (the trace) */
} mcs_sd_miss_t;

/* Failures in a row (each tried again after MCS_SD_RETRY_MS), or this long without a success, and the card has failed */
#ifndef MCS_SD_FAILS
#define MCS_SD_FAILS 5u
#endif
#define MCS_SD_FAIL_US 1000000u
#define MCS_SD_RETRY_MS 20u
#define MCS_SD_TAIL 8u                  /* the last sectors written that mcs_sd_tail_ok() can check */

typedef struct {
    uint32_t stored;                    /* records put */
    uint32_t programmed;                /* records on the card (a write finished for them) */
    uint32_t win_hi;                    /* records 0..win_hi-1 have been in the window */
    uint32_t win_low;                   /* the fewest records the window held ahead of the reader while the
                                           card held more (UINT32_MAX: never measured) */
    uint32_t misses;                    /* a get for a record stored but not in the window yet */
    uint32_t writes, write_sectors, reads, read_sectors, flushes, rewrites;
    uint32_t errors;                    /* card operations that failed (retried) */
    uint32_t put_full;                  /* puts refused: the queue was full */
    uint32_t seeks;                     /* the window refilled from an earlier record (a pause) */
    mcs_sd_miss_t miss[MCS_SD_MISS_LOG];
} mcs_sd_stats_t;

bool mcs_sd_init(const mcs_sd_cfg_t *cfg);    /* the card must be up (sd_up()) */
/* a second stream of whole sectors at the lowest priority (the tick trace): next gives the next sector to write, if
   any (its buffer must stay put until done); done says how it went */
void mcs_sd_side(bool (*next)(uint32_t *lba, const uint8_t **buf), void (*done)(bool ok));
void mcs_sd_clear(void);
bool mcs_sd_put(const mcs_record_t *r);       /* append; false: no room now (call service, try again) */
uint32_t mcs_sd_room(void);                   /* records put would take now */
void mcs_sd_end(void);                        /* no more records for a while: write the partial sector now */
bool mcs_sd_get(uint32_t i, mcs_record_t *r); /* record i from the window; false: not there (yet) */
void mcs_sd_service(uint32_t read_index);     /* the main loop: drive the card; the reader is at read_index */
void mcs_sd_seek(uint32_t i);                 /* record i is to be read again: refill the window from it (at rest) */
/* The card failed: mcs_sd_service() starts nothing more. What the store holds (its queue, how far it got) stays: once the
   same card is up again, its last sectors read back right (mcs_sd_tail_ok, k 0 the newest: a card losing its power can lose
   what it had just accepted), mcs_sd_recover() goes on from there, the reader at read. */
bool mcs_sd_failed(void);
bool mcs_sd_tail_lba(uint32_t k, uint32_t *lba);     /* false: no such sector */
bool mcs_sd_tail_ok(uint32_t k, const uint8_t *sector);
void mcs_sd_recover(uint32_t read);
const mcs_sd_stats_t *mcs_sd_stats(void);

#endif
