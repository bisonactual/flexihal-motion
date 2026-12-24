// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  mc_spool_sd.h - the spool's SD card on the Flexi-HAL A7 (uFlexiNET micro-SD on SPI1): sd_spi.c's port on the
  board, the card's start-up, its spool region, and the store's RAM, for mc_spool.c's SD store (MCS_STORE_SD)

  Part of spool-motioncore. Compiles into grblHAL (GPLv3).

  The bus is shared with the W5500 (and FatFs, for job files): grblHAL's users of SPI1 run their transactions to the
  end inside one call, from the foreground; the spool's driver does not (it returns between steps). So each of them
  calls spi_shared_bus_wait() before selecting its chip: the spool's
  step in progress is finished first (a DMA block, or a read's data token).
*/

#ifndef MC_SPOOL_SD_H
#define MC_SPOOL_SD_H

#include <stdbool.h>
#include <stdint.h>

void mc_spool_sd_init(void);                 // at start-up: the port; the card starts in the background
// The foreground: the card's start-up and the store. keep: a job's records are stored, so a card that failed is taken back
// only as it was (the same card, its file where it was, the last sectors written there), without clearing the store; rest:
// the machine is at rest (finding the file blocks).
void mc_spool_sd_service(uint32_t read, bool keep, bool rest);
void mc_spool_sd_test_pull(int how);         // bench: 1 the card's data line reads high (pulled), 2 low, 0 the card again
bool mc_spool_sd_ready(void);                // the store can be used (card up, region confirmed)
bool mc_spool_sd_can_take(void);             // the region has room for more records (else the spool is full)
void mc_spool_sd_report(char *buf, int len);
void mc_spool_sd_miss_report(void);          // $MCS=SDMISS
void mc_spool_sd_usb_cpu_report(void);       // $MCS=USBCPU // one [MCSD:...] line
void mc_spool_sd_gauge(bool running);        // each realtime pass: the foreground's pauses while a job runs
void mc_spool_sd_gauge_reset(void);          // at a job's start
void mc_spool_sd_parts(uint32_t feed_us, uint32_t fed, uint32_t run_us, uint32_t ticks, uint32_t replans);
void mc_spool_sd_parts_report(char *buf, int len);  // [MCPASS]: a single core's passes, reading against planning

void mc_spool_sd_probe_gauge(bool probing);  // each realtime pass: the foreground's pauses while a probe move runs
void mc_spool_sd_probe_report(char *buf, int len);
void mc_spool_sd_job_check(void);            // a new job: the card's spool file still where it was
bool mc_spool_sd_card_test(void);            // $MCS=CARDTEST: the card check again (nothing stored)
uint32_t mc_spool_sd_trace_region(uint32_t *lba0);  // the tick trace's sectors in the spool file (0: no card)
void mc_spool_sd_card_report(char *buf, int len);  // [MCSDCARD]: the card's identity and its check
void mc_spool_sd_wd_pass(void);              // each realtime pass and each delay-loop pass: the watchdog's view
void mc_spool_sd_wd_reset(void);
void mc_spool_sd_wd_report(char *buf, int len);    // [MCWD]
void mc_spool_sd_stamp(int at);              // the spool's realtime hook: 0 entry, 1 the hooks below done, 2 exit
void mc_spool_sd_stamps(uint32_t *enter, uint32_t *mid, uint32_t *exit_);
uint32_t mc_spool_sd_us(void);               // microseconds (DWT)

// The shared SPI: true while the spool's driver is in the middle of a transaction on the bus.
bool spi_shared_bus_busy(void);
// For grblHAL's other users of the bus, before they select their chip: lets the spool's step finish.
void spi_shared_bus_wait(void);

#endif
