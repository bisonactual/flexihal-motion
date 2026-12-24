// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (c) 2026 bisonactual

/*
  sd_spi.c - an SD card on a shared SPI bus, without waiting (sd_spi.h)

  Part of spool-motioncore. Written from the SD Association's Physical Layer Simplified Specification (SPI
  mode: commands, R1/R3/R7, data tokens 0xFE/0xFC/0xFD, data response, busy on DO), not from another driver.

  One operation at a time, a state machine moved on by sd_poll(). The steps:

    ready   take the bus, select, one byte: 0xFF means the card is ready, anything else means it is still
            programming: deselect, give the bus back, look again next poll
    command 0xFF, six bytes, R1 within eight bytes
    read    per block: up to TOKEN_PEEK bytes looking for 0xFE (stays selected), then 512 bytes by DMA and the
            two CRC bytes; after the last block of a CMD18, CMD12
    write   per block: 0xFF, the token, 512 bytes by DMA, two CRC bytes, the data response; the card is then
            busy: a single-block write is done there (buffer free, card programming); a multi-block write
            waits for ready before the next block (letting go of the bus meanwhile) and ends with the stop
            token
*/

#include "sd_spi.h"

#include <stddef.h>
#include <string.h>

#define TOKEN_PEEK 8u       /* bytes looked at per poll while waiting for a read token */

enum { OP_NONE = 0, OP_INIT, OP_READ, OP_WRITE };

enum {
    /* init */
    I_START, I_CMD0, I_CMD8, I_ACMD41, I_CMD58, I_CMD16, I_CSD, I_CID,
    /* read */
    R_READY, R_TOKEN, R_DMA, R_STOP,
    /* write */
    W_READY, W_SEND, W_DMA, W_NEXT, W_STOP,
    /* idle with the card busy after a write */
    B_IDLE
};

void (*sd_busy_hook)(uint32_t lba, uint32_t us, char what) = NULL;

static struct {
    const sd_port_t *p;
    uint8_t op, step;
    sd_err_t err;
    bool up, hc, busy, held, sel, release_mid;
    uint32_t lba, n, i;
    uint8_t *rbuf;
    const uint8_t *wbuf;
    uint32_t t_op, t_step, t_busy, t_held, busy_lba;
    char busy_what;
    uint32_t tries;
    uint32_t sectors;
    uint32_t win_lo, win_n;     /* writes allowed here only; none until set */
    uint8_t csd[16];
    uint8_t cid[16];            /* maker, OEM, product name, revision, serial, date; zeros if the card did not give it */
    sd_op_t last;
} sd = { .release_mid = false };

/* ---- the bus ---- */

static uint32_t now(void) { return sd.p->now_us(); }

static bool bus_take(void)
{
    if (sd.held)
        return true;
    if (!sd.p->bus_take())
        return false;
    sd.held = true;
    sd.t_held = now();
    return true;
}

static void bus_give(void)
{
    if (sd.sel) {
        sd.p->select(false);
        sd.sel = false;
    }
    if (sd.held) {
        uint32_t h = now() - sd.t_held;
        if (h > sd.last.us_bus_max)
            sd.last.us_bus_max = h;
        sd.p->bus_give();
        sd.held = false;
    }
}

static void select_card(void)
{
    if (!sd.sel) {
        sd.p->select(true);
        sd.sel = true;
    }
}

static uint8_t x(uint8_t b) { return sd.p->xchg(b); }

/* a command and its R1 (0xFF: no answer); the card must be selected */
static uint8_t command(uint8_t idx, uint32_t arg)
{
    uint8_t crc = idx == 0 ? 0x95 : idx == 8 ? 0x87 : 0x01;
    x(0xFF);
    x((uint8_t)(0x40 | idx));
    x((uint8_t)(arg >> 24));
    x((uint8_t)(arg >> 16));
    x((uint8_t)(arg >> 8));
    x((uint8_t)arg);
    x(crc);
    uint8_t r = 0xFF;
    for (int k = 0; k < 8 && (r & 0x80); k++)
        r = x(0xFF);
    return r;
}

static uint32_t addr(uint32_t lba) { return sd.hc ? lba : lba * SD_SECTOR; }

/* ---- ending things ---- */

static void finish(sd_err_t e)
{
    sd.err = e;
    sd.last.err = e;
    sd.last.us_total = now() - sd.t_op;
    if (e != SD_OK && sd.sel)
        x(0xFF);
    bus_give();
    sd.op = OP_NONE;
    sd.step = sd.busy ? B_IDLE : 0;
}

static void busy_start(uint32_t lba, char what)
{
    sd.busy = true;
    sd.t_busy = now();
    sd.busy_lba = lba;
    sd.busy_what = what;
}

/* the card was found ready: close its busy period */
static void busy_end(void)
{
    if (!sd.busy)
        return;
    uint32_t us = now() - sd.t_busy;
    sd.busy = false;
    if (sd_busy_hook)
        sd_busy_hook(sd.busy_lba, us, sd.busy_what);
    if (sd.op == OP_WRITE && (sd.step == W_NEXT || sd.step == W_STOP) && us > sd.last.us_busy_max)
        sd.last.us_busy_max = us;
}

/* Ready? Takes the bus and selects; true leaves both held. False: busy, both given back (or the bus is with
   someone else). Times out a card that stays busy, and an operation whose card never looks ready (pulled out, the line
   low, nothing busy before it). */
static bool ready(bool release)
{
    if (!bus_take())
        return false;
    if (!sd.sel) {
        select_card();
        x(0xFF);            /* a card just selected may not drive DO on the first byte: found on the real
                               card (1b), which read 0xFF there while busy mid-CMD25 */
    }
    if (x(0xFF) == 0xFF) {
        busy_end();
        return true;
    }
    if ((sd.busy && now() - sd.t_busy > SD_BUSY_TIMEOUT_US) ||
        (sd.op != OP_NONE && now() - sd.t_op > SD_BUSY_TIMEOUT_US)) {
        sd.busy = false;
        finish(SD_E_BUSY);
        return false;
    }
    if (release)
        bus_give();
    return false;
}

/* ---- starting ---- */

void sd_attach(const sd_port_t *port) { sd.p = port; }

void sd_write_window(uint32_t lo, uint32_t n)
{
    sd.win_lo = lo;
    sd.win_n = n;
}
void sd_release_between_blocks(bool on) { sd.release_mid = on; }

static bool start(uint8_t op, uint8_t step, uint32_t lba, uint32_t n)
{
    if (sd.op != OP_NONE || !sd.p)
        return false;
    memset(&sd.last, 0, sizeof(sd.last));
    sd.last.kind = op == OP_INIT ? 'I' : op == OP_READ ? 'R' : 'W';
    sd.last.lba = lba;
    sd.last.n = n;
    sd.op = op;
    sd.step = step;
    sd.lba = lba;
    sd.n = n;
    sd.i = 0;
    sd.err = SD_OK;
    sd.t_op = sd.t_step = now();
    return true;
}

bool sd_start_init(void)
{
    sd.up = false;
    sd.busy = false;
    sd.tries = 0;
    return start(OP_INIT, I_START, 0, 0);
}

bool sd_start_read(uint32_t lba, uint8_t *buf, uint32_t n)
{
    if (!sd.up || n == 0 || lba + n > sd.sectors || lba + n < lba) {
        sd.err = sd.up ? SD_E_RANGE : SD_E_STATE;
        return false;
    }
    if (!start(OP_READ, R_READY, lba, n))
        return false;
    sd.rbuf = buf;
    return true;
}

bool sd_start_write(uint32_t lba, const uint8_t *buf, uint32_t n)
{
    if (!sd.up || n == 0 || lba + n > sd.sectors || lba + n < lba || lba < sd.win_lo ||
        lba + n > sd.win_lo + sd.win_n) {
        sd.err = sd.up ? SD_E_RANGE : SD_E_STATE;
        return false;
    }
    if (!start(OP_WRITE, W_READY, lba, n))
        return false;
    sd.wbuf = buf;
    return true;
}

/* ---- the steps ---- */

static void step_init(void)
{
    switch (sd.step) {
    case I_START:
        if (!bus_take())
            return;
        sd.p->clock(false);
        sd.p->select(false);        /* CS high while >= 74 clocks go out */
        for (int k = 0; k < 10; k++)
            x(0xFF);
        bus_give();
        sd.step = I_CMD0;
        return;

    case I_CMD0: {
        if (!bus_take())
            return;
        select_card();
        uint8_t r = command(0, 0);
        bus_give();
        if (r == 0x01)
            sd.step = I_CMD8;
        else if (++sd.tries > 20)
            finish(SD_E_NOCARD);
        return;
    }

    case I_CMD8: {
        if (!bus_take())
            return;
        select_card();
        uint8_t r = command(8, 0x1AA), b[4] = { 0 };
        if (r == 0x01)
            for (int k = 0; k < 4; k++)
                b[k] = x(0xFF);
        bus_give();
        if (r != 0x01 || (b[2] & 0x0F) != 0x01 || b[3] != 0xAA) {
            finish(SD_E_V1);
            return;
        }
        sd.step = I_ACMD41;
        sd.t_step = now();
        return;
    }

    case I_ACMD41: {
        if (!bus_take())
            return;
        select_card();
        uint8_t r = command(55, 0);
        if (r <= 0x01)
            r = command(41, 0x40000000u);   /* HCS: we take high-capacity cards */
        bus_give();
        if (r == 0x00)
            sd.step = I_CMD58;
        else if (now() - sd.t_step > SD_INIT_TIMEOUT_US)
            finish(SD_E_INIT);
        return;
    }

    case I_CMD58: {
        if (!bus_take())
            return;
        select_card();
        uint8_t r = command(58, 0), ocr[4] = { 0 };
        if (r == 0x00)
            for (int k = 0; k < 4; k++)
                ocr[k] = x(0xFF);
        bus_give();
        if (r != 0x00 || !(ocr[0] & 0x80)) {
            finish(SD_E_INIT);
            return;
        }
        sd.hc = (ocr[0] & 0x40) != 0;
        sd.step = sd.hc ? I_CSD : I_CMD16;
        return;
    }

    case I_CMD16: {
        if (!bus_take())
            return;
        select_card();
        uint8_t r = command(16, SD_SECTOR);
        bus_give();
        if (r != 0x00)
            finish(SD_E_INIT);
        else
            sd.step = I_CSD;
        return;
    }

    case I_CSD: {
        /* the CSD is a 16-byte data block: at start-up only, its token wait is done here at once */
        if (!bus_take())
            return;
        select_card();
        uint8_t r = command(9, 0), t = 0xFF;
        uint32_t t0 = now();
        if (r == 0x00)
            while ((t = x(0xFF)) == 0xFF && now() - t0 < SD_TOKEN_TIMEOUT_US) {}
        if (t != 0xFE) {
            bus_give();
            finish(SD_E_INIT);
            return;
        }
        for (int k = 0; k < 16; k++)
            sd.csd[k] = x(0xFF);
        x(0xFF);
        x(0xFF);
        bus_give();
        if ((sd.csd[0] >> 6) == 1) {            /* CSD 2.0: (C_SIZE + 1) * 512 KB */
            uint32_t c = ((uint32_t)(sd.csd[7] & 0x3F) << 16) | ((uint32_t)sd.csd[8] << 8) | sd.csd[9];
            sd.sectors = (c + 1) * 1024u;
        } else {                                /* CSD 1.0 */
            uint32_t rbl = sd.csd[5] & 0x0F;
            uint32_t c = ((uint32_t)(sd.csd[6] & 0x03) << 10) | ((uint32_t)sd.csd[7] << 2) | (sd.csd[8] >> 6);
            uint32_t mult = ((sd.csd[9] & 0x03) << 1) | (sd.csd[10] >> 7);
            sd.sectors = (c + 1) << (mult + 2 + rbl - 9);
        }
        sd.step = I_CID;
        return;
    }

    case I_CID: {
        /* the CID (CMD10), 16 bytes like the CSD: who made the card and what it is, for the card check's report.
           Not needed to run: a card that does not give it still starts. */
        if (!bus_take())
            return;
        select_card();
        uint8_t r = command(10, 0), t = 0xFF;
        uint32_t t0 = now();
        if (r == 0x00)
            while ((t = x(0xFF)) == 0xFF && now() - t0 < SD_TOKEN_TIMEOUT_US) {}
        memset(sd.cid, 0, sizeof(sd.cid));
        if (t == 0xFE) {
            for (int k = 0; k < 16; k++)
                sd.cid[k] = x(0xFF);
            x(0xFF);
            x(0xFF);
        }
        bus_give();
        sd.p->clock(true);
        sd.up = true;
        finish(SD_OK);
        return;
    }
    }
}

/* CMD12, the end of a CMD18: a stuff byte follows the command, then R1 (returned), then (R1b) busy */
static uint8_t read_stop(void)
{
    x(0xFF);
    x(0x40 | 12);
    x(0); x(0); x(0); x(0);
    x(0x01);
    x(0xFF);
    uint8_t r = 0xFF;
    for (int k = 0; k < 8 && (r & 0x80); k++)
        r = x(0xFF);
    if (!(r & 0x80) && x(0xFF) != 0xFF)
        busy_start(sd.lba + sd.n - 1, 'C');
    return r;
}

/* a block that did not come: a CMD18 is ended with its CMD12 all the same, or the card goes on sending */
static void read_fail(void)
{
    if (sd.n > 1)
        read_stop();
    finish(SD_E_TOKEN);
}

static void step_read(void)
{
    switch (sd.step) {
    case R_READY: {
        uint32_t t = now();
        if (!ready(true))
            return;
        sd.last.us_ready = t - sd.t_op;
        uint8_t r = command(sd.n > 1 ? 18 : 17, addr(sd.lba));
        if (r != 0x00) {
            finish(SD_E_CMD);
            return;
        }
        sd.step = R_TOKEN;
        sd.t_step = now();
        /* fall through: often the token is there already */
    }
    /* fallthrough */
    case R_TOKEN:
        for (uint32_t k = 0; k < TOKEN_PEEK; k++) {
            uint8_t b = x(0xFF);
            if (b == 0xFE) {
                uint32_t w = now() - sd.t_step;
                if (w > sd.last.us_token_max)
                    sd.last.us_token_max = w;
                sd.p->dma(NULL, sd.rbuf + sd.i * SD_SECTOR, SD_SECTOR);
                sd.step = R_DMA;
                return;
            }
            if (b != 0xFF) {
                read_fail();
                return;
            }
        }
        if (now() - sd.t_step > SD_TOKEN_TIMEOUT_US)
            read_fail();
        return;

    case R_DMA:
        if (sd.p->dma_busy())
            return;
        x(0xFF);
        x(0xFF);
        if (++sd.i < sd.n) {
            sd.step = R_TOKEN;
            sd.t_step = now();
            return;
        }
        if (sd.n == 1) {
            finish(SD_OK);
            return;
        }
        sd.step = R_STOP;
        /* fallthrough */
    case R_STOP:
        finish(read_stop() & 0x80 ? SD_E_CMD : SD_OK);
        return;
    }
}

static void step_write(void)
{
    switch (sd.step) {
    case W_READY: {
        uint32_t t = now();
        if (!ready(true))
            return;
        sd.last.us_ready = t - sd.t_op;
        uint8_t r = command(sd.n > 1 ? 25 : 24, addr(sd.lba));
        if (r != 0x00) {
            finish(SD_E_CMD);
            return;
        }
        sd.step = W_SEND;
    }
    /* fallthrough */
    case W_SEND:
        x(0xFF);
        x(sd.n > 1 ? 0xFC : 0xFE);
        sd.p->dma(sd.wbuf + sd.i * SD_SECTOR, NULL, SD_SECTOR);
        sd.step = W_DMA;
        return;

    case W_DMA: {
        if (sd.p->dma_busy())
            return;
        x(0xFF);
        x(0xFF);                        /* CRC (off in SPI mode) */
        uint8_t resp = x(0xFF);
        sd.last.data_resp = resp;
        if ((resp & 0x1F) != 0x05) {
            if (sd.n > 1) {             /* end the transaction before giving up */
                x(0xFD);
                x(0xFF);
                busy_start(sd.lba + sd.i, 'S');
            }
            finish(SD_E_WRITE);
            return;
        }
        busy_start(sd.lba + sd.i, 'W');
        sd.last.blocks_ok++;
        if (++sd.i < sd.n) {
            sd.step = W_NEXT;
            if (sd.release_mid)
                bus_give();
            return;
        }
        if (sd.n == 1) {
            finish(SD_OK);              /* the buffer is free; the card programs on its own */
            return;
        }
        sd.step = W_STOP;
        if (sd.release_mid)
            bus_give();
        return;
    }

    case W_NEXT:
        if (!ready(sd.release_mid))
            return;
        sd.step = W_SEND;
        step_write();
        return;

    case W_STOP:
        if (!ready(sd.release_mid))
            return;
        x(0xFD);
        x(0xFF);
        busy_start(sd.lba + sd.n - 1, 'S');
        finish(SD_OK);
        return;
    }
}

void sd_poll(void)
{
    if (!sd.p)
        return;
    switch (sd.op) {
    case OP_INIT:
        step_init();
        break;
    case OP_READ:
        step_read();
        break;
    case OP_WRITE:
        step_write();
        break;
    default:
        /* idle: keep an eye on a programming card, so its busy time is measured and the next start is quick */
        if (sd.busy && ready(true))
            bus_give();
        break;
    }
}

bool sd_running(void) { return sd.op != OP_NONE; }
bool sd_card_busy(void) { return sd.busy; }
bool sd_up(void) { return sd.up; }
sd_err_t sd_error(void) { return sd.err; }
const sd_op_t *sd_last(void) { return &sd.last; }
uint32_t sd_sectors(void) { return sd.sectors; }
const uint8_t *sd_cid_csd(void) { return sd.csd; }
const uint8_t *sd_cid(void) { return sd.cid; }
