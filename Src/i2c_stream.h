/*
  i2c_stream.h - grblHAL io_stream over I2C (ESP-AT transport)
                 for STM32F4xx

  Part of grblHAL
*/

#pragma once

#include "grbl/hal.h"

#if I2C_ENABLE && I2C_STREAM_ENABLE

/*  Board-level overrides (put these in your board .h before including this):
 *
 *    #define I2C_STREAM_ADDRESS      0x20
 *    #define I2C_STREAM_DRDY_PORT    GPIOA
 *    #define I2C_STREAM_DRDY_PIN     0
 *    #define I2C_STREAM_DRDY_IRQn    EXTI0_IRQn
 *    #define I2C_STREAM_DRDY_HANDLER EXTI0_IRQHandler
 *    #define I2C_STREAM_MAX_PAYLOAD  256
 */

/*  Call once at startup (before claiming the stream) to register it with
 *  the grblHAL stream manager.  */
void i2cStreamRegister (void);

/*  Call from your execute_realtime / main-loop polling hook.
 *  Drains the TX ring buffer (one DMA frame per call) and services
 *  any pending DRDY (incoming data from ESP).  */
void i2cStreamPoll (sys_state_t state);

#endif /* I2C_ENABLE && I2C_STREAM_ENABLE */
