/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
*/

/*
 * Native AT32F435/437 I2C LLD.
 *
 * The AT32 peripheral is the byte-count/reload generation used by the
 * ChibiOS STM32 I2Cv2 driver, not the F405 I2Cv1 event state machine.  This
 * implementation intentionally keeps the public VESC I2CConfig layout while
 * translating each transaction to the AT32 firmware-library operations.
 */

#include "hal.h"

#if HAL_USE_I2C || defined(__DOXYGEN__)

#define AT32_I2C_EVENT_MASK (I2C_TDIS_FLAG | I2C_RDBF_FLAG |              \
                             I2C_ACKFAIL_FLAG | I2C_STOPF_FLAG |          \
                             I2C_TDC_FLAG | I2C_TCRLD_FLAG)
#define AT32_I2C_ERROR_MASK (I2C_BUSERR_FLAG | I2C_ARLOST_FLAG |          \
                             I2C_OUF_FLAG | I2C_PECERR_FLAG |             \
                             I2C_TMOUT_FLAG | I2C_ALERTF_FLAG)
#define AT32_I2C_DATA_INTERRUPTS (I2C_TD_INT | I2C_RD_INT | I2C_TDC_INT)

/* Values supplied by the AT32F435/437 V2.2.6 BSP for PCLK1 = 144 MHz. */
#define AT32_I2C_CLKCTRL_100K 0x70F03C6BU
#define AT32_I2C_CLKCTRL_200K 0x30F03C6BU
#define AT32_I2C_CLKCTRL_400K 0x10F03D6BU

#if AT32_I2C_USE_I2C1 || defined(__DOXYGEN__)
I2CDriver I2CD1;
#endif
#if AT32_I2C_USE_I2C2 || defined(__DOXYGEN__)
I2CDriver I2CD2;
#endif
#if AT32_I2C_USE_I2C3 || defined(__DOXYGEN__)
I2CDriver I2CD3;
#endif

static uint32_t at32_i2c_clock_control(const I2CConfig *config) {
  switch (config->clock_speed) {
  case 100000U:
    return AT32_I2C_CLKCTRL_100K;
  case 200000U:
    return AT32_I2C_CLKCTRL_200K;
  case 400000U:
    return AT32_I2C_CLKCTRL_400K;
  default:
    osalSysHalt("unsupported AT32 I2C clock");
    return AT32_I2C_CLKCTRL_100K;
  }
}

static void at32_i2c_disable_transaction_irqs(I2CDriver *i2cp) {
  i2c_interrupt_enable(i2cp->i2c, AT32_I2C_DATA_INTERRUPTS |
                       I2C_ACKFIAL_INT | I2C_STOP_INT | I2C_ERR_INT, FALSE);
}

static void at32_i2c_abort(I2CDriver *i2cp) {
  at32_i2c_disable_transaction_irqs(i2cp);
  if (i2cp->i2c->ctrl1_bit.i2cen != 0U) {
    i2c_stop_generate(i2cp->i2c);
  }
}

static uint8_t at32_i2c_chunk_size(size_t bytes) {
  return (uint8_t)((bytes > MAX_TRANSFER_CNT) ? MAX_TRANSFER_CNT : bytes);
}

static i2c_reload_stop_mode_type at32_i2c_chunk_mode(size_t bytes) {
  return (bytes > MAX_TRANSFER_CNT) ? I2C_RELOAD_MODE : I2C_SOFT_STOP_MODE;
}

static void at32_i2c_setup_tx(I2CDriver *i2cp, i2c_start_mode_type start) {
  i2c_transmit_set(i2cp->i2c, (uint16_t)(i2cp->addr << 1U),
                   at32_i2c_chunk_size(i2cp->txbytes),
                   at32_i2c_chunk_mode(i2cp->txbytes), start);
}

static void at32_i2c_setup_rx(I2CDriver *i2cp, i2c_start_mode_type start) {
  i2c_transmit_set(i2cp->i2c, (uint16_t)(i2cp->addr << 1U),
                   at32_i2c_chunk_size(i2cp->rxbytes),
                   at32_i2c_chunk_mode(i2cp->rxbytes), start);
}

static void at32_i2c_decode_errors(I2CDriver *i2cp, uint32_t status) {
  if ((status & I2C_BUSERR_FLAG) != 0U) {
    i2cp->errors |= I2C_BUS_ERROR;
  }
  if ((status & I2C_ARLOST_FLAG) != 0U) {
    i2cp->errors |= I2C_ARBITRATION_LOST;
  }
  if ((status & I2C_OUF_FLAG) != 0U) {
    i2cp->errors |= I2C_OVERRUN;
  }
  if ((status & I2C_PECERR_FLAG) != 0U) {
    i2cp->errors |= I2C_PEC_ERROR;
  }
  if ((status & I2C_TMOUT_FLAG) != 0U) {
    i2cp->errors |= I2C_TIMEOUT;
  }
  if ((status & I2C_ALERTF_FLAG) != 0U) {
    i2cp->errors |= I2C_SMB_ALERT;
  }
}

static void at32_i2c_serve_event(I2CDriver *i2cp, uint32_t status) {
  i2c_type *dp = i2cp->i2c;

  if ((status & I2C_ACKFAIL_FLAG) != 0U) {
    i2c_flag_clear(dp, I2C_ACKFAIL_FLAG);
    i2cp->errors |= I2C_ACK_FAILURE;
    at32_i2c_disable_transaction_irqs(i2cp);
    i2c_stop_generate(dp);
    _i2c_wakeup_error_isr(i2cp);
    return;
  }

  if ((status & I2C_TDIS_FLAG) != 0U && i2cp->state == I2C_ACTIVE_TX &&
      i2cp->txbytes > 0U) {
    i2c_data_send(dp, *i2cp->txptr++);
    i2cp->txbytes--;
  }

  if ((status & I2C_RDBF_FLAG) != 0U && i2cp->state == I2C_ACTIVE_RX &&
      i2cp->rxbytes > 0U) {
    *i2cp->rxptr++ = i2c_data_receive(dp);
    i2cp->rxbytes--;
  }

  if ((status & I2C_TCRLD_FLAG) != 0U) {
    if (i2cp->state == I2C_ACTIVE_TX) {
      at32_i2c_setup_tx(i2cp, I2C_WITHOUT_START);
    } else {
      at32_i2c_setup_rx(i2cp, I2C_WITHOUT_START);
    }
    return;
  }

  if ((status & I2C_TDC_FLAG) != 0U) {
    if (i2cp->state == I2C_ACTIVE_TX && i2cp->rxbytes > 0U) {
      i2cp->state = I2C_ACTIVE_RX;
      i2c_interrupt_enable(dp, I2C_TD_INT, FALSE);
      i2c_interrupt_enable(dp, I2C_RD_INT, TRUE);
      at32_i2c_setup_rx(i2cp, I2C_GEN_START_READ);
      return;
    }

    at32_i2c_disable_transaction_irqs(i2cp);
    i2c_stop_generate(dp);
    _i2c_wakeup_isr(i2cp);
  }
}

static void at32_i2c_serve_error(I2CDriver *i2cp, uint32_t status) {
  at32_i2c_decode_errors(i2cp, status);
  i2c_flag_clear(i2cp->i2c, status & AT32_I2C_ERROR_MASK);
  at32_i2c_disable_transaction_irqs(i2cp);
  i2c_stop_generate(i2cp->i2c);
  if (i2cp->errors != I2C_NO_ERROR) {
    _i2c_wakeup_error_isr(i2cp);
  }
}

static void at32_i2c_irq(I2CDriver *i2cp, bool error_vector) {
  uint32_t status = i2cp->i2c->sts;

  if (error_vector) {
    at32_i2c_serve_error(i2cp, status);
  } else {
    at32_i2c_serve_event(i2cp, status);
    if ((status & I2C_STOPF_FLAG) != 0U) {
      i2c_flag_clear(i2cp->i2c, I2C_STOPF_FLAG);
    }
  }
}

#if AT32_I2C_USE_I2C1
OSAL_IRQ_HANDLER(VectorBC) {
  OSAL_IRQ_PROLOGUE();
  at32_i2c_irq(&I2CD1, false);
  OSAL_IRQ_EPILOGUE();
}
OSAL_IRQ_HANDLER(VectorC0) {
  OSAL_IRQ_PROLOGUE();
  at32_i2c_irq(&I2CD1, true);
  OSAL_IRQ_EPILOGUE();
}
#endif

#if AT32_I2C_USE_I2C2
OSAL_IRQ_HANDLER(VectorC4) {
  OSAL_IRQ_PROLOGUE();
  at32_i2c_irq(&I2CD2, false);
  OSAL_IRQ_EPILOGUE();
}
OSAL_IRQ_HANDLER(VectorC8) {
  OSAL_IRQ_PROLOGUE();
  at32_i2c_irq(&I2CD2, true);
  OSAL_IRQ_EPILOGUE();
}
#endif

#if AT32_I2C_USE_I2C3
OSAL_IRQ_HANDLER(Vector160) {
  OSAL_IRQ_PROLOGUE();
  at32_i2c_irq(&I2CD3, false);
  OSAL_IRQ_EPILOGUE();
}
OSAL_IRQ_HANDLER(Vector164) {
  OSAL_IRQ_PROLOGUE();
  at32_i2c_irq(&I2CD3, true);
  OSAL_IRQ_EPILOGUE();
}
#endif

void i2c_lld_init(void) {
#if AT32_I2C_USE_I2C1
  i2cObjectInit(&I2CD1);
  I2CD1.thread = NULL;
  I2CD1.i2c = I2C1;
#endif
#if AT32_I2C_USE_I2C2
  i2cObjectInit(&I2CD2);
  I2CD2.thread = NULL;
  I2CD2.i2c = I2C2;
#endif
#if AT32_I2C_USE_I2C3
  i2cObjectInit(&I2CD3);
  I2CD3.thread = NULL;
  I2CD3.i2c = I2C3;
#endif
}

void i2c_lld_start(I2CDriver *i2cp) {
  i2c_type *dp = i2cp->i2c;

  if (i2cp->config->op_mode != OPMODE_I2C) {
    osalSysHalt("AT32 SMBus mode not implemented");
  }
  (void)i2cp->config->duty_cycle;

  if (i2cp->state == I2C_STOP) {
#if AT32_I2C_USE_I2C1
    if (i2cp == &I2CD1) {
      crm_periph_clock_enable(CRM_I2C1_PERIPH_CLOCK, TRUE);
      i2c_reset(I2C1);
      nvicEnableVector((uint32_t)I2C1_EVT_IRQn, AT32_I2C_I2C1_IRQ_PRIORITY);
      nvicEnableVector((uint32_t)I2C1_ERR_IRQn, AT32_I2C_I2C1_IRQ_PRIORITY);
    }
#endif
#if AT32_I2C_USE_I2C2
    if (i2cp == &I2CD2) {
      crm_periph_clock_enable(CRM_I2C2_PERIPH_CLOCK, TRUE);
      i2c_reset(I2C2);
      nvicEnableVector((uint32_t)I2C2_EVT_IRQn, AT32_I2C_I2C2_IRQ_PRIORITY);
      nvicEnableVector((uint32_t)I2C2_ERR_IRQn, AT32_I2C_I2C2_IRQ_PRIORITY);
    }
#endif
#if AT32_I2C_USE_I2C3
    if (i2cp == &I2CD3) {
      crm_periph_clock_enable(CRM_I2C3_PERIPH_CLOCK, TRUE);
      i2c_reset(I2C3);
      nvicEnableVector((uint32_t)I2C3_EVT_IRQn, AT32_I2C_I2C3_IRQ_PRIORITY);
      nvicEnableVector((uint32_t)I2C3_ERR_IRQn, AT32_I2C_I2C3_IRQ_PRIORITY);
    }
#endif
  }

  i2c_enable(dp, FALSE);
  i2c_init(dp, 0U, at32_i2c_clock_control(i2cp->config));
  i2c_flag_clear(dp, I2C_ACKFAIL_FLAG | I2C_STOPF_FLAG |
                 AT32_I2C_ERROR_MASK);
  i2c_enable(dp, TRUE);
}

void i2c_lld_stop(I2CDriver *i2cp) {
  if (i2cp->state == I2C_STOP) {
    return;
  }

  at32_i2c_abort(i2cp);
  i2c_enable(i2cp->i2c, FALSE);

#if AT32_I2C_USE_I2C1
  if (i2cp == &I2CD1) {
    nvicDisableVector((uint32_t)I2C1_EVT_IRQn);
    nvicDisableVector((uint32_t)I2C1_ERR_IRQn);
    crm_periph_clock_enable(CRM_I2C1_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_I2C_USE_I2C2
  if (i2cp == &I2CD2) {
    nvicDisableVector((uint32_t)I2C2_EVT_IRQn);
    nvicDisableVector((uint32_t)I2C2_ERR_IRQn);
    crm_periph_clock_enable(CRM_I2C2_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_I2C_USE_I2C3
  if (i2cp == &I2CD3) {
    nvicDisableVector((uint32_t)I2C3_EVT_IRQn);
    nvicDisableVector((uint32_t)I2C3_ERR_IRQn);
    crm_periph_clock_enable(CRM_I2C3_PERIPH_CLOCK, FALSE);
  }
#endif
}

static msg_t at32_i2c_wait_bus(I2CDriver *i2cp) {
  systime_t start = osalOsGetSystemTimeX();
  systime_t end = start + OSAL_MS2ST(AT32_I2C_BUSY_TIMEOUT);

  while (true) {
    osalSysLock();
    if (i2c_flag_get(i2cp->i2c, I2C_BUSYF_FLAG) == RESET) {
      return MSG_OK;
    }
    if (!osalOsIsTimeWithinX(osalOsGetSystemTimeX(), start, end)) {
      return MSG_TIMEOUT;
    }
    osalSysUnlock();
  }
}

msg_t i2c_lld_master_receive_timeout(I2CDriver *i2cp, i2caddr_t addr,
                                     uint8_t *rxbuf, size_t rxbytes,
                                     systime_t timeout) {
  msg_t msg;

  i2cp->errors = I2C_NO_ERROR;
  i2cp->addr = addr;
  i2cp->rxptr = rxbuf;
  i2cp->rxbytes = rxbytes;
  i2cp->txptr = NULL;
  i2cp->txbytes = 0U;

  osalSysUnlock();
  if (at32_i2c_wait_bus(i2cp) != MSG_OK) {
    return MSG_TIMEOUT;
  }

  i2c_flag_clear(i2cp->i2c, I2C_ACKFAIL_FLAG | I2C_STOPF_FLAG |
                 AT32_I2C_ERROR_MASK);
  i2c_interrupt_enable(i2cp->i2c, I2C_RD_INT | I2C_TDC_INT |
                       I2C_ACKFIAL_INT | I2C_STOP_INT | I2C_ERR_INT, TRUE);
  at32_i2c_setup_rx(i2cp, I2C_GEN_START_READ);

  msg = osalThreadSuspendTimeoutS(&i2cp->thread, timeout);
  if (msg == MSG_TIMEOUT) {
    at32_i2c_abort(i2cp);
  }
  return msg;
}

msg_t i2c_lld_master_transmit_timeout(I2CDriver *i2cp, i2caddr_t addr,
                                      const uint8_t *txbuf, size_t txbytes,
                                      uint8_t *rxbuf, size_t rxbytes,
                                      systime_t timeout) {
  msg_t msg;

  i2cp->errors = I2C_NO_ERROR;
  i2cp->addr = addr;
  i2cp->txptr = txbuf;
  i2cp->txbytes = txbytes;
  i2cp->rxptr = rxbuf;
  i2cp->rxbytes = rxbytes;

  osalSysUnlock();
  if (at32_i2c_wait_bus(i2cp) != MSG_OK) {
    return MSG_TIMEOUT;
  }

  i2c_flag_clear(i2cp->i2c, I2C_ACKFAIL_FLAG | I2C_STOPF_FLAG |
                 AT32_I2C_ERROR_MASK);
  i2c_interrupt_enable(i2cp->i2c, I2C_TD_INT | I2C_TDC_INT |
                       I2C_ACKFIAL_INT | I2C_STOP_INT | I2C_ERR_INT, TRUE);
  at32_i2c_setup_tx(i2cp, I2C_GEN_START_WRITE);

  msg = osalThreadSuspendTimeoutS(&i2cp->thread, timeout);
  if (msg == MSG_TIMEOUT) {
    at32_i2c_abort(i2cp);
  }
  return msg;
}

#endif /* HAL_USE_I2C */
