/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
*/

/* Native AT32F435/437 I2C low-level driver for the ChibiOS 3 I2C API. */

#ifndef _I2C_LLD_H_
#define _I2C_LLD_H_

#if HAL_USE_I2C || defined(__DOXYGEN__)

#include "at32f435_437_conf.h"

#if !defined(AT32_I2C_USE_I2C1) || defined(__DOXYGEN__)
#define AT32_I2C_USE_I2C1                  FALSE
#endif

#if !defined(AT32_I2C_USE_I2C2) || defined(__DOXYGEN__)
#define AT32_I2C_USE_I2C2                  FALSE
#endif

#if !defined(AT32_I2C_USE_I2C3) || defined(__DOXYGEN__)
#define AT32_I2C_USE_I2C3                  FALSE
#endif

#if !defined(AT32_I2C_BUSY_TIMEOUT) || defined(__DOXYGEN__)
#define AT32_I2C_BUSY_TIMEOUT              50U
#endif

#if !defined(AT32_I2C_I2C1_IRQ_PRIORITY) || defined(__DOXYGEN__)
#define AT32_I2C_I2C1_IRQ_PRIORITY         10U
#endif

#if !defined(AT32_I2C_I2C2_IRQ_PRIORITY) || defined(__DOXYGEN__)
#define AT32_I2C_I2C2_IRQ_PRIORITY         10U
#endif

#if !defined(AT32_I2C_I2C3_IRQ_PRIORITY) || defined(__DOXYGEN__)
#define AT32_I2C_I2C3_IRQ_PRIORITY         10U
#endif

#if !AT32_I2C_USE_I2C1 && !AT32_I2C_USE_I2C2 && !AT32_I2C_USE_I2C3
#error "I2C driver activated but no AT32 I2C peripheral assigned"
#endif

#if AT32_I2C_USE_I2C1 && !OSAL_IRQ_IS_VALID_PRIORITY(AT32_I2C_I2C1_IRQ_PRIORITY)
#error "Invalid IRQ priority assigned to I2C1"
#endif
#if AT32_I2C_USE_I2C2 && !OSAL_IRQ_IS_VALID_PRIORITY(AT32_I2C_I2C2_IRQ_PRIORITY)
#error "Invalid IRQ priority assigned to I2C2"
#endif
#if AT32_I2C_USE_I2C3 && !OSAL_IRQ_IS_VALID_PRIORITY(AT32_I2C_I2C3_IRQ_PRIORITY)
#error "Invalid IRQ priority assigned to I2C3"
#endif

typedef uint16_t i2caddr_t;
typedef uint32_t i2cflags_t;

/* Keep the VESC/STM32 I2Cv1 configuration shape so board files stay intact. */
typedef enum {
  OPMODE_I2C = 1,
  OPMODE_SMBUS_DEVICE = 2,
  OPMODE_SMBUS_HOST = 3
} i2copmode_t;

typedef enum {
  STD_DUTY_CYCLE = 1,
  FAST_DUTY_CYCLE_2 = 2,
  FAST_DUTY_CYCLE_16_9 = 3
} i2cdutycycle_t;

typedef struct {
  i2copmode_t     op_mode;
  uint32_t        clock_speed;
  i2cdutycycle_t  duty_cycle;
} I2CConfig;

typedef struct I2CDriver I2CDriver;

struct I2CDriver {
  i2cstate_t                state;
  const I2CConfig           *config;
  i2cflags_t                errors;
#if I2C_USE_MUTUAL_EXCLUSION || defined(__DOXYGEN__)
  mutex_t                   mutex;
#endif
#if defined(I2C_DRIVER_EXT_FIELDS)
  I2C_DRIVER_EXT_FIELDS
#endif
  thread_reference_t        thread;
  const uint8_t             *txptr;
  size_t                    txbytes;
  uint8_t                   *rxptr;
  size_t                    rxbytes;
  i2caddr_t                 addr;
  i2c_type                  *i2c;
};

#define i2c_lld_get_errors(i2cp) ((i2cp)->errors)

#if !defined(__DOXYGEN__)
#if AT32_I2C_USE_I2C1
extern I2CDriver I2CD1;
#endif
#if AT32_I2C_USE_I2C2
extern I2CDriver I2CD2;
#endif
#if AT32_I2C_USE_I2C3
extern I2CDriver I2CD3;
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif
  void i2c_lld_init(void);
  void i2c_lld_start(I2CDriver *i2cp);
  void i2c_lld_stop(I2CDriver *i2cp);
  msg_t i2c_lld_master_receive_timeout(I2CDriver *i2cp,
                                       i2caddr_t addr,
                                       uint8_t *rxbuf,
                                       size_t rxbytes,
                                       systime_t timeout);
  msg_t i2c_lld_master_transmit_timeout(I2CDriver *i2cp,
                                        i2caddr_t addr,
                                        const uint8_t *txbuf,
                                        size_t txbytes,
                                        uint8_t *rxbuf,
                                        size_t rxbytes,
                                        systime_t timeout);
#ifdef __cplusplus
}
#endif

#endif /* HAL_USE_I2C */
#endif /* _I2C_LLD_H_ */
