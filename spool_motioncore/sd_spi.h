// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  sd_spi.h - an SD card on a shared SPI bus, without waiting: the spool's card driver

  Part of spool-motioncore.

  Every call returns at once. A sector read or write is started and then moved on by sd_poll(), which the
  caller runs from its main loop between its other work; each sd_poll() does one bounded step (a command and
  its response, a few bytes of a wait, starting or finishing a 512-byte DMA transfer). While the card is busy
  programming, the driver lets go of chip select and of the bus, so another device on the same SPI (the
  uFlexiNET's W5500) can use it, and only looks again at the next sd_poll(). Waiting for a read's data token
  keeps the card selected (the card is in a transaction then), but only for as long as the card takes to
  find the data: no wait spins.

  The card is addressed by raw 512-byte sectors (no file system). SDHC/SDXC (v2, block addressed) and v2
  SDSC (byte addressed) cards; v1 and MMC cards are refused (SD_E_V1).

  The board supplies the SPI through sd_port_t: chip select, single bytes, a DMA block transfer, the clock,
  and arbitration of the shared bus.
*/

#ifndef SD_SPI_H
#define SD_SPI_H

#include <stdbool.h>
#include <stdint.h>

#define SD_SECTOR 512u

typedef struct {
    void (*select)(bool on);            /* CS low when on; on false the port also clocks one 0xFF so the card lets
                                           go of MISO */
    uint8_t (*xchg)(uint8_t out);       /* one byte each way */
    void (*dma)(const uint8_t *tx, uint8_t *rx, uint32_t n);  /* start: tx NULL sends 0xFF, rx NULL discards */
    bool (*dma_busy)(void);
    void (*clock)(bool fast);           /* false: <= 400 kHz for start-up; true: the working clock */
    bool (*bus_take)(void);             /* false: another device has the bus now */
    void (*bus_give)(void);
    uint32_t (*now_us)(void);
} sd_port_t;

typedef enum {
    SD_OK = 0,
    SD_E_NOCARD,            /* no answer to CMD0 */
    SD_E_V1,                /* not a v2 card */
    SD_E_INIT,              /* ACMD41 never finished, or OCR/CSD unreadable */
    SD_E_CMD,               /* a command answered with an error */
    SD_E_TOKEN,             /* read: an error token, or no data token in time */
    SD_E_WRITE,             /* write: data rejected (CRC or write error) */
    SD_E_BUSY,              /* the card stayed busy longer than SD_BUSY_TIMEOUT_US */
    SD_E_RANGE,             /* sector out of the card */
    SD_E_STATE              /* a start while an operation runs, or before the card is up */
} sd_err_t;

#ifndef SD_TOKEN_TIMEOUT_US
#define SD_TOKEN_TIMEOUT_US 250000u     /* read data token (the SD spec's limit for SDHC is 100 ms) */
#endif
#ifndef SD_BUSY_TIMEOUT_US
#define SD_BUSY_TIMEOUT_US 2000000u     /* write busy (the spec's limit for SDHC is 250 ms; measured, not assumed) */
#endif
#ifndef SD_INIT_TIMEOUT_US
#define SD_INIT_TIMEOUT_US 1500000u     /* ACMD41 */
#endif

/* What the last operation did, for the caller's measurements. Times in microseconds. */
typedef struct {
    uint8_t kind;               /* 'R', 'W', 'I' */
    uint32_t lba, n;
    sd_err_t err;
    uint32_t us_total;          /* start to done (the card may still be programming then) */
    uint32_t us_ready;          /* waiting at the start for a busy card (the previous write's programming) */
    uint32_t us_token_max;      /* read: command to data token, worst block */
    uint32_t us_busy_max;       /* write: programming between blocks of this operation, worst */
    uint32_t us_bus_max;        /* longest stretch this operation held the bus */
    uint8_t data_resp;          /* write: the card's data response to the last block sent (0x05 accepted) */
    uint32_t blocks_ok;         /* write: blocks the card accepted */
} sd_op_t;

/* Optional: called once for every busy period that ends, with how long the card stayed busy (from the data
   response, the stop token or CMD12, to the first poll that found it ready), the sector, and what it followed:
   'W' a data block, 'S' a multi-block write's stop token, 'C' a multi-block read's CMD12. */
extern void (*sd_busy_hook)(uint32_t lba, uint32_t us, char what);

void sd_attach(const sd_port_t *port);

bool sd_start_init(void);                                   /* power-up sequence, CSD; ends at the fast clock */
bool sd_start_read(uint32_t lba, uint8_t *buf, uint32_t n); /* n sectors: CMD17, or CMD18 + CMD12 */
bool sd_start_write(uint32_t lba, const uint8_t *buf, uint32_t n);  /* CMD24, or CMD25 + stop token */

void sd_poll(void);

bool sd_running(void);          /* an operation is in progress (its buffer is in use) */
bool sd_card_busy(void);        /* the card is (as far as the last look showed) still programming */
bool sd_up(void);               /* initialised */
sd_err_t sd_error(void);        /* of the last operation */
const sd_op_t *sd_last(void);
uint32_t sd_sectors(void);      /* capacity, from the CSD */
const uint8_t *sd_cid_csd(void);/* 16 bytes CSD */
const uint8_t *sd_cid(void);    /* 16 bytes CID (CMD10); zeros if the card did not give it */

/* Writes go only to sectors lo .. lo+n-1; any other write is refused at the start (SD_E_RANGE). Until this
   is called no write goes anywhere: a card holding anything else (a file system) is safe by default. The window
   survives sd_start_init(). */
void sd_write_window(uint32_t lo, uint32_t n);

/* Multi-block writes: let go of the card and bus while it programs between blocks (true), or hold CS and
   poll MISO (false, the default). Measured on the A7 bench (1b): a card deselected mid-CMD25
   writes on correctly, but another device's transaction on the bus between its blocks (the W5500) makes it
   drop the write (data response 0xFF). So nothing else may use the bus inside a CMD25 anyway, and releasing
   gains nothing; single-block writes (CMD24) release the bus between sectors safely. */
void sd_release_between_blocks(bool on);

#endif
