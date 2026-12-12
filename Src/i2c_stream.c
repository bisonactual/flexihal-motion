/*
  i2c_stream.c - grblHAL io_stream implementation over I2C (ESP-AT transport)
                 for STM32F4xx

  Framing protocol (length-prefixed):
    TX (host → ESP):
      Byte 0:   0xAA        (start marker)
      Byte 1:   length_hi   (payload length, big-endian)
      Byte 2:   length_lo
      Bytes 3…: payload

    RX (ESP → host):
      Same layout. Host reads 3-byte header first, then payload_length bytes.

  Data-ready signaling:
    The ESP asserts a dedicated GPIO (I2C_STREAM_DRDY_PIN) low when it has
    data waiting. An EXTI interrupt on that pin triggers a non-blocking
    I2C read sequence. A `await_rx` flag (borrowed from i2c.c conventions)
    gates re-entry.

  TX path:
    Non-blocking DMA via i2c_send() (I2C_Master_Transmit_DMA). The header
    and payload are assembled into a single flat staging buffer before the
    DMA transfer so the I2C peripheral sees one contiguous transaction.

  Part of grblHAL

  Copyright (c) 2025 — see grblHAL licence
*/

#include "main.h"
#include "driver.h"
#include "i2c.h"

#include "grbl/hal.h"
#include "grbl/protocol.h"
#include "grbl/stream.h"

#if I2C_ENABLE && I2C_STREAM_ENABLE

/* -------------------------------------------------------------------------
 * Configuration — override in your board header if needed
 * ---------------------------------------------------------------------- */

#ifndef I2C_STREAM_ADDRESS
#  define I2C_STREAM_ADDRESS    0x20        /* 7-bit I2C address of ESP-AT */
#endif

#ifndef I2C_STREAM_DRDY_PORT
#  define I2C_STREAM_DRDY_PORT  GPIOA
#endif

#ifndef I2C_STREAM_DRDY_PIN
#  define I2C_STREAM_DRDY_PIN   0           /* PA0 — change to suit your board */
#endif

#ifndef I2C_STREAM_DRDY_IRQn
#  define I2C_STREAM_DRDY_IRQn  EXTI0_IRQn
#endif

#ifndef I2C_STREAM_DRDY_HANDLER
#  define I2C_STREAM_DRDY_HANDLER EXTI0_IRQHandler
#endif

/* Frame constants */
#define FRAME_START_MARKER  0xAAu
#define FRAME_HEADER_LEN    3u              /* marker + 2-byte length */

/* Maximum single payload in either direction.
   Must fit in both the TX staging buffer and the I2C peripheral's DMA. */
#ifndef I2C_STREAM_MAX_PAYLOAD
#  define I2C_STREAM_MAX_PAYLOAD  256u
#endif

#define TX_STAGING_SIZE  (FRAME_HEADER_LEN + I2C_STREAM_MAX_PAYLOAD)

/* -------------------------------------------------------------------------
 * Module state
 * ---------------------------------------------------------------------- */

static stream_rx_buffer_t         rxbuf  = {0};
static stream_tx_buffer_t         txbuf  = {0};
static enqueue_realtime_command_ptr enqueue_realtime_command = NULL;

/* Flat staging buffer written before each DMA TX.
   Static so it remains valid for the lifetime of the DMA transfer. */
static uint8_t tx_staging[TX_STAGING_SIZE];

/* RX header + payload scratch.
   The read sequence is split into two I2C transactions:
     1. Read FRAME_HEADER_LEN bytes to discover payload length.
     2. Read payload_length bytes into the ring buffer (or scratch if needed).
   We use a small header scratch buffer; payload goes straight into rxbuf. */
static uint8_t rx_header[FRAME_HEADER_LEN];

/* Mirrors the convention in i2c.c — set while an async RX is outstanding. */
static volatile bool await_rx = false;

/* Set by the DRDY EXTI ISR; consumed by the stream task / polling hook. */
static volatile bool drdy_pending = false;

static const io_stream_t *i2cStreamInit (uint32_t baud_rate);

/* -------------------------------------------------------------------------
 * Stream registry entry (mirrors the pattern in serial.c)
 * ---------------------------------------------------------------------- */

static io_stream_status_t i2c_stream_status = {
    .baud_rate = 0,         /* not applicable for I2C transport */
    .format = {
        .width    = Serial_8bit,
        .stopbits = Serial_StopBits1,
        .parity   = Serial_ParityNone,
    }
};

static io_stream_properties_t i2c_stream_props = {
    .type              = StreamType_Serial,
    .instance          = 8,             /* pick an instance ID not used by serial.c */
    .flags.claimable   = On,
    .flags.claimed     = Off,
    .flags.can_set_baud = Off,          /* baud has no meaning over I2C */
    .flags.modbus_ready = Off,
    .claim             = i2cStreamInit,
};

static const io_stream_status_t *i2cGetStatus (uint8_t instance)
{
    (void)instance;
    i2c_stream_status.flags = i2c_stream_props.flags;
    return &i2c_stream_status;
}

void i2cStreamRegister (void)
{
    static io_stream_details_t streams = {
        .n_streams = 1,
        .streams   = &i2c_stream_props,
    };
    stream_register_streams(&streams);
}

/* -------------------------------------------------------------------------
 * DRDY GPIO — init & EXTI ISR
 * ---------------------------------------------------------------------- */

static void drdy_gpio_init (void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {
        .Pin   = (1u << I2C_STREAM_DRDY_PIN),
        .Mode  = GPIO_MODE_IT_FALLING,  /* ESP asserts low when data ready */
        .Pull  = GPIO_PULLUP,
        .Speed = GPIO_SPEED_FREQ_LOW,
    };
    HAL_GPIO_Init(I2C_STREAM_DRDY_PORT, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(I2C_STREAM_DRDY_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(I2C_STREAM_DRDY_IRQn);
}

void I2C_STREAM_DRDY_HANDLER (void)
{
    HAL_GPIO_EXTI_IRQHandler(1u << I2C_STREAM_DRDY_PIN);
}

/* Called by HAL from within the EXTI handler above */
void HAL_GPIO_EXTI_Callback (uint16_t GPIO_Pin)
{
    if(GPIO_Pin == (1u << I2C_STREAM_DRDY_PIN))
        drdy_pending = true;
}

/* -------------------------------------------------------------------------
 * Internal: RX frame reader
 *
 * Call when drdy_pending is true and !await_rx.
 * Performs two blocking I2C reads (header then payload) and pushes the
 * received bytes through the realtime-command filter into rxbuf.
 *
 * Blocking reads are used here deliberately: the DRDY interrupt already
 * told us data is waiting, so the bus turnaround is bounded. Callers are
 * expected to invoke this from a cooperative polling context (e.g. the
 * grblHAL foreground loop via the execute_realtime hook), not from an ISR.
 * ---------------------------------------------------------------------- */

static void i2c_stream_do_rx (void)
{
    I2C_HandleTypeDef *hi2c = I2C_GetPort();

    /* 1. Read frame header */
    if(HAL_I2C_Master_Receive(hi2c, I2C_STREAM_ADDRESS << 1,
                               rx_header, FRAME_HEADER_LEN, 10) != HAL_OK)
        return;

    if(rx_header[0] != FRAME_START_MARKER)
        return;                             /* framing error — discard */

    uint16_t payload_len = ((uint16_t)rx_header[1] << 8) | rx_header[2];

    if(payload_len == 0 || payload_len > I2C_STREAM_MAX_PAYLOAD)
        return;                             /* sanity check */

    /* 2. Read payload bytes one by one into the ring buffer,
          running each byte through the realtime-command filter first. */
    uint8_t scratch[I2C_STREAM_MAX_PAYLOAD];

    if(HAL_I2C_Master_Receive(hi2c, I2C_STREAM_ADDRESS << 1,
                               scratch, payload_len, 50) != HAL_OK)
        return;

    for(uint16_t i = 0; i < payload_len; i++) {
        uint8_t c = scratch[i];
        if(!enqueue_realtime_command(c)) {
            uint16_t next_head = BUFNEXT(rxbuf.head, rxbuf);
            if(next_head == rxbuf.tail)
                rxbuf.overflow = 1;
            else {
                rxbuf.data[rxbuf.head] = c;
                rxbuf.head = next_head;
            }
        }
    }
}

/* -------------------------------------------------------------------------
 * Internal: TX frame builder + DMA send
 *
 * Assembles header + payload into tx_staging[], then hands the buffer to
 * i2c_send() which uses DMA (non-blocking). The caller must not modify
 * tx_staging until the DMA completes; because tx_staging is module-static
 * and we gate on wait_ready() before re-entering, this is safe.
 * ---------------------------------------------------------------------- */

static bool i2c_stream_send_frame (const uint8_t *data, uint16_t len)
{
    if(len == 0 || len > I2C_STREAM_MAX_PAYLOAD)
        return false;

    tx_staging[0] = FRAME_START_MARKER;
    tx_staging[1] = (uint8_t)(len >> 8);
    tx_staging[2] = (uint8_t)(len & 0xFF);
    memcpy(&tx_staging[FRAME_HEADER_LEN], data, len);

    /* i2c_send() from i2c.c — uses I2C_Master_Transmit_DMA internally.
       block=false: returns immediately after starting DMA. */
    return i2c_send(I2C_STREAM_ADDRESS, tx_staging,
                    FRAME_HEADER_LEN + len, /*block=*/false);
}

/* -------------------------------------------------------------------------
 * io_stream interface — RX side
 * ---------------------------------------------------------------------- */

static int32_t i2cStreamGetC (void)
{
    uint_fast16_t tail = rxbuf.tail;

    if(tail == rxbuf.head)
        return -1;

    int32_t data = (int32_t)rxbuf.data[tail];
    rxbuf.tail   = BUFNEXT(tail, rxbuf);

    return data;
}

static uint16_t i2cStreamRxFree (void)
{
    uint16_t tail = rxbuf.tail, head = rxbuf.head;

    return (RX_BUFFER_SIZE - 1) - BUFCOUNT(head, tail, RX_BUFFER_SIZE);
}

static uint16_t i2cStreamRxCount (void)
{
    uint32_t tail = rxbuf.tail, head = rxbuf.head;

    return BUFCOUNT(head, tail, RX_BUFFER_SIZE);
}

static void i2cStreamRxFlush (void)
{
    rxbuf.tail = rxbuf.head;
}

static void i2cStreamRxCancel (void)
{
    rxbuf.data[rxbuf.head] = ASCII_CAN;
    rxbuf.tail = rxbuf.head;
    rxbuf.head = BUFNEXT(rxbuf.head, rxbuf);
}

static bool i2cStreamSuspendInput (bool suspend)
{
    return stream_rx_suspend(&rxbuf, suspend);
}

static bool i2cStreamDisable (bool disable)
{
    if(disable)
        HAL_NVIC_DisableIRQ(I2C_STREAM_DRDY_IRQn);
    else
        HAL_NVIC_EnableIRQ(I2C_STREAM_DRDY_IRQn);

    return true;
}

/* -------------------------------------------------------------------------
 * io_stream interface — TX side
 * ---------------------------------------------------------------------- */

static bool i2cStreamPutC (const uint8_t c)
{
    uint16_t next_head = BUFNEXT(txbuf.head, txbuf);

    while(txbuf.tail == next_head) {
        if(!hal.stream_blocking_callback())
            return false;
    }

    txbuf.data[txbuf.head] = c;
    txbuf.head = next_head;

    return true;
}

static void i2cStreamWriteS (const char *s)
{
    uint8_t c;
    const uint8_t *ptr = (const uint8_t *)s;

    while((c = *ptr++) != '\0')
        i2cStreamPutC(c);
}

static void i2cStreamWrite (const uint8_t *s, uint16_t length)
{
    const uint8_t *ptr = s;

    while(length--)
        i2cStreamPutC(*ptr++);
}

static void i2cStreamTxFlush (void)
{
    txbuf.tail = txbuf.head;
}

static uint16_t i2cStreamTxCount (void)
{
    uint32_t tail = txbuf.tail, head = txbuf.head;

    return BUFCOUNT(head, tail, TX_BUFFER_SIZE);
}

/*
 * i2cStreamFlushTx — drain the TX ring buffer over I2C.
 *
 * grblHAL does not have a dedicated "flush" hook in io_stream_t, so this
 * function is meant to be called from the execute_realtime / foreground
 * polling hook (see i2cStreamPoll below). It batches as many bytes as will
 * fit into a single I2C_STREAM_MAX_PAYLOAD frame and sends them via DMA.
 * Multiple frames are sent if the ring buffer holds more than one payload's
 * worth of data, but we yield between them (each call sends at most one
 * frame) so we don't starve the rest of the system.
 */
static void i2cStreamFlushTx (void)
{
    uint16_t count = i2cStreamTxCount();

    if(count == 0)
        return;

    /* Respect DMA / I2C bus — don't start a new transfer while one is live */
    I2C_HandleTypeDef *hi2c = I2C_GetPort();
    if(hi2c->State != HAL_I2C_STATE_READY)
        return;

    uint16_t len = (count > I2C_STREAM_MAX_PAYLOAD)
                   ? (uint16_t)I2C_STREAM_MAX_PAYLOAD
                   : count;

    /* Copy 'len' bytes from the ring buffer into the staging area.
       We must not call i2c_stream_send_frame until the bytes are in
       tx_staging (memcpy is done inside i2c_stream_send_frame). */
    uint8_t tmp[I2C_STREAM_MAX_PAYLOAD];
    uint_fast16_t tail = txbuf.tail;

    for(uint16_t i = 0; i < len; i++) {
        tmp[i]  = txbuf.data[tail];
        tail    = BUFNEXT(tail, txbuf);
    }

    if(i2c_stream_send_frame(tmp, len))
        txbuf.tail = tail;              /* advance tail only on success */
}

/* -------------------------------------------------------------------------
 * io_stream interface — realtime command handler
 * ---------------------------------------------------------------------- */

static bool i2cStreamEnqueueRtCommand (uint8_t c)
{
    return enqueue_realtime_command(c);
}

static enqueue_realtime_command_ptr i2cStreamSetRtHandler (enqueue_realtime_command_ptr handler)
{
    enqueue_realtime_command_ptr prev = enqueue_realtime_command;

    if(handler)
        enqueue_realtime_command = handler;

    return prev;
}

/* -------------------------------------------------------------------------
 * Polling hook — call this from your execute_realtime / main loop hook.
 *
 * Handles two things:
 *   1. Draining the TX ring buffer over I2C (one DMA frame per call).
 *   2. Servicing a pending DRDY (incoming data from ESP).
 *
 * The grblHAL driver can register this as an on_execute_realtime callback,
 * or call it explicitly from the driver's polling routine.
 * ---------------------------------------------------------------------- */

void i2cStreamPoll (sys_state_t state)
{
    /* TX: try to send one frame worth of buffered data */
    i2cStreamFlushTx();

    /* RX: service a pending DRDY if the bus is free */
    if(drdy_pending && !await_rx) {
        I2C_HandleTypeDef *hi2c = I2C_GetPort();
        if(hi2c->State == HAL_I2C_STATE_READY) {
            drdy_pending = false;
            i2c_stream_do_rx();
        }
    }
}

/* -------------------------------------------------------------------------
 * Baud-rate stub — not meaningful over I2C but required by the interface
 * ---------------------------------------------------------------------- */

static bool i2cStreamSetBaudRate (uint32_t baud_rate)
{
    (void)baud_rate;
    return false;                       /* I2C clock is fixed at init time */
}

/* -------------------------------------------------------------------------
 * Init
 * ---------------------------------------------------------------------- */

static const io_stream_t *i2cStreamInit (uint32_t baud_rate)
{
    static const io_stream_t stream = {
        .type                  = StreamType_Serial,
        .instance              = 8,
        .is_connected          = stream_connected,
        .read                  = i2cStreamGetC,
        .write                 = i2cStreamWriteS,
        .write_n               = i2cStreamWrite,
        .write_char            = i2cStreamPutC,
        .enqueue_rt_command    = i2cStreamEnqueueRtCommand,
        .get_rx_buffer_free    = i2cStreamRxFree,
        .get_rx_buffer_count   = i2cStreamRxCount,
        .get_tx_buffer_count   = i2cStreamTxCount,
        .reset_write_buffer    = i2cStreamTxFlush,
        .reset_read_buffer     = i2cStreamRxFlush,
        .cancel_read_buffer    = i2cStreamRxCancel,
        .suspend_read          = i2cStreamSuspendInput,
        .disable_rx            = i2cStreamDisable,
        .set_baud_rate         = i2cStreamSetBaudRate,
        .set_enqueue_rt_handler = i2cStreamSetRtHandler,
    };

    if(!i2c_stream_props.flags.claimable || i2c_stream_props.flags.claimed)
        return NULL;

    i2c_stream_props.flags.claimed = On;

    (void)baud_rate;                    /* not used */

    /* I2C peripheral must already be started (call i2c_start() in driver.c
       before claiming this stream). */
    I2C_HandleTypeDef *hi2c = I2C_GetPort();
    if(hi2c->State == HAL_I2C_STATE_RESET)
        i2c_start();

    drdy_gpio_init();

    stream_set_defaults(&stream, 0);

    return &stream;
}

#endif /* I2C_ENABLE && I2C_STREAM_ENABLE */
