/* ChibiOS Serial low-level driver for the native AT32F435/437 USART block. */

#include "hal.h"

#if HAL_USE_SERIAL || defined(__DOXYGEN__)

#define AT32_USART_RX_ERROR_MASK          (USART_ROERR_FLAG | \
                                           USART_NERR_FLAG  | \
                                           USART_FERR_FLAG  | \
                                           USART_PERR_FLAG)
#define AT32_USART_RX_SERVICE_MASK        (AT32_USART_RX_ERROR_MASK | \
                                           USART_RDBF_FLAG)

#if AT32_SERIAL_USE_USART1 || defined(__DOXYGEN__)
SerialDriver SD1;
#endif

#if AT32_SERIAL_USE_USART2 || defined(__DOXYGEN__)
SerialDriver SD2;
#endif

#if AT32_SERIAL_USE_USART3 || defined(__DOXYGEN__)
SerialDriver SD3;
volatile uint32_t at32_serial_usart3_irq_count;
volatile uint32_t at32_serial_usart3_rx_irq_count;
volatile uint32_t at32_serial_usart3_tx_irq_count;
volatile uint32_t at32_serial_usart3_error_count;
#endif

#if AT32_SERIAL_USE_UART4 || defined(__DOXYGEN__)
SerialDriver SD4;
volatile uint32_t at32_serial_uart4_irq_count;
volatile uint32_t at32_serial_uart4_rx_irq_count;
volatile uint32_t at32_serial_uart4_tx_irq_count;
volatile uint32_t at32_serial_uart4_error_count;
#endif

#if AT32_SERIAL_USE_UART5 || defined(__DOXYGEN__)
SerialDriver SD5;
#endif

#if AT32_SERIAL_USE_USART6 || defined(__DOXYGEN__)
SerialDriver SD6;
#endif

#if AT32_SERIAL_USE_UART7 || defined(__DOXYGEN__)
SerialDriver SD7;
#endif

#if AT32_SERIAL_USE_UART8 || defined(__DOXYGEN__)
SerialDriver SD8;
#endif

static const SerialConfig default_config = {
  SERIAL_DEFAULT_BITRATE,
  0U,
  AT32_USART_CTRL2_STOP1_BITS,
  0U
};

static void at32_sd_configure(SerialDriver *sdp,
                              const SerialConfig *config) {
  usart_type *u = sdp->usart;
  uint32_t peripheral_clock;
  uint32_t divisor;

  if (config->speed == 0U) {
    osalSysHalt("zero USART baud");
  }

  peripheral_clock = ((u == USART1) || (u == USART6)) ?
                     AT32_PCLK2 : AT32_PCLK1;
  divisor = (peripheral_clock + (config->speed / 2U)) / config->speed;
  if ((divisor == 0U) || (divisor > 0xFFFFU)) {
    osalSysHalt("invalid USART baud");
  }

  u->ctrl1 = 0U;
  u->ctrl2 = 0U;
  u->ctrl3 = 0U;
  u->baudr = divisor;
  u->ctrl2 = config->ctrl2;
  u->ctrl3 = config->ctrl3 | AT32_USART_CTRL3_ERRIEN;

  /* AT32 clears receive/error status through STS followed by DT reads. */
  (void)u->sts;
  (void)u->dt;

  u->ctrl1 = config->ctrl1 |
             AT32_USART_CTRL1_UEN |
             AT32_USART_CTRL1_PERRIEN |
             AT32_USART_CTRL1_RDBFIEN |
             AT32_USART_CTRL1_TEN |
             AT32_USART_CTRL1_REN;
}

static void at32_sd_deconfigure(usart_type *u) {
  u->ctrl1 = 0U;
  u->ctrl2 = 0U;
  u->ctrl3 = 0U;
}

static void at32_sd_set_error(SerialDriver *sdp, uint32_t sts) {
  eventflags_t flags = 0U;

  if ((sts & USART_ROERR_FLAG) != 0U) {
    flags |= SD_OVERRUN_ERROR;
  }
  if ((sts & USART_PERR_FLAG) != 0U) {
    flags |= SD_PARITY_ERROR;
  }
  if ((sts & USART_FERR_FLAG) != 0U) {
    flags |= SD_FRAMING_ERROR;
  }
  if ((sts & USART_NERR_FLAG) != 0U) {
    flags |= SD_NOISE_ERROR;
  }

  if (flags != 0U) {
#if AT32_SERIAL_USE_USART3
    if (sdp == &SD3) {
      at32_serial_usart3_error_count++;
    }
#endif
#if AT32_SERIAL_USE_UART4
#if AT32_SERIAL_USE_USART3
    else if (sdp == &SD4) {
#else
    if (sdp == &SD4) {
#endif
      at32_serial_uart4_error_count++;
    }
#endif
    chnAddFlagsI(sdp, flags);
  }
}

static void at32_sd_serve_interrupt(SerialDriver *sdp) {
  usart_type *u = sdp->usart;
  uint32_t sts = u->sts;

#if AT32_SERIAL_USE_USART3
  if (sdp == &SD3) {
    at32_serial_usart3_irq_count++;
  }
#endif
#if AT32_SERIAL_USE_UART4
#if AT32_SERIAL_USE_USART3
  else if (sdp == &SD4) {
#else
  if (sdp == &SD4) {
#endif
    at32_serial_uart4_irq_count++;
  }
#endif

  while ((sts & AT32_USART_RX_SERVICE_MASK) != 0U) {
    uint8_t data = (uint8_t)u->dt;

    osalSysLockFromISR();
    if ((sts & AT32_USART_RX_ERROR_MASK) != 0U) {
      at32_sd_set_error(sdp, sts);
    }
    if ((sts & USART_RDBF_FLAG) != 0U) {
#if AT32_SERIAL_USE_USART3
      if (sdp == &SD3) {
        at32_serial_usart3_rx_irq_count++;
      }
#endif
#if AT32_SERIAL_USE_UART4
#if AT32_SERIAL_USE_USART3
      else if (sdp == &SD4) {
#else
      if (sdp == &SD4) {
#endif
        at32_serial_uart4_rx_irq_count++;
      }
#endif
      sdIncomingDataI(sdp, data);
    }
    osalSysUnlockFromISR();

    sts = u->sts;
  }

  if (((u->ctrl1 & AT32_USART_CTRL1_TDBEIEN) != 0U) &&
      ((u->sts & USART_TDBE_FLAG) != 0U)) {
    msg_t data;

    osalSysLockFromISR();
    data = oqGetI(&sdp->oqueue);
    if (data < Q_OK) {
      chnAddFlagsI(sdp, CHN_OUTPUT_EMPTY);
      u->ctrl1 = (u->ctrl1 & ~AT32_USART_CTRL1_TDBEIEN) |
                 AT32_USART_CTRL1_TDCIEN;
    } else {
      u->dt = (uint32_t)data;
#if AT32_SERIAL_USE_USART3
      if (sdp == &SD3) {
        at32_serial_usart3_tx_irq_count++;
      }
#endif
#if AT32_SERIAL_USE_UART4
#if AT32_SERIAL_USE_USART3
      else if (sdp == &SD4) {
#else
      if (sdp == &SD4) {
#endif
        at32_serial_uart4_tx_irq_count++;
      }
#endif
    }
    osalSysUnlockFromISR();
  }

  if (((u->ctrl1 & AT32_USART_CTRL1_TDCIEN) != 0U) &&
      ((u->sts & USART_TDC_FLAG) != 0U)) {
    osalSysLockFromISR();
    if (oqIsEmptyI(&sdp->oqueue)) {
      chnAddFlagsI(sdp, CHN_TRANSMISSION_END);
    }
    u->ctrl1 &= ~AT32_USART_CTRL1_TDCIEN;
    u->sts = ~USART_TDC_FLAG;
    osalSysUnlockFromISR();
  }
}

#if AT32_SERIAL_USE_USART1 || defined(__DOXYGEN__)
static void at32_sd_notify1(io_queue_t *qp) {
  (void)qp;
  USART1->ctrl1 |= AT32_USART_CTRL1_TDBEIEN;
}

OSAL_IRQ_HANDLER(VectorD4) {
  OSAL_IRQ_PROLOGUE();
  at32_sd_serve_interrupt(&SD1);
  OSAL_IRQ_EPILOGUE();
}
#endif

#if AT32_SERIAL_USE_USART2 || defined(__DOXYGEN__)
static void at32_sd_notify2(io_queue_t *qp) {
  (void)qp;
  USART2->ctrl1 |= AT32_USART_CTRL1_TDBEIEN;
}

OSAL_IRQ_HANDLER(VectorD8) {
  OSAL_IRQ_PROLOGUE();
  at32_sd_serve_interrupt(&SD2);
  OSAL_IRQ_EPILOGUE();
}
#endif

#if AT32_SERIAL_USE_USART3 || defined(__DOXYGEN__)
static void at32_sd_notify3(io_queue_t *qp) {
  (void)qp;
  USART3->ctrl1 |= AT32_USART_CTRL1_TDBEIEN;
}

OSAL_IRQ_HANDLER(VectorDC) {
  OSAL_IRQ_PROLOGUE();
  at32_sd_serve_interrupt(&SD3);
  OSAL_IRQ_EPILOGUE();
}
#endif

#if AT32_SERIAL_USE_UART5 || defined(__DOXYGEN__)
static void at32_sd_notify5(io_queue_t *qp) {
  (void)qp;
  UART5->ctrl1 |= AT32_USART_CTRL1_TDBEIEN;
}

OSAL_IRQ_HANDLER(Vector114) {
  OSAL_IRQ_PROLOGUE();
  at32_sd_serve_interrupt(&SD5);
  OSAL_IRQ_EPILOGUE();
}
#endif

#if AT32_SERIAL_USE_USART6 || defined(__DOXYGEN__)
static void at32_sd_notify6(io_queue_t *qp) {
  (void)qp;
  USART6->ctrl1 |= AT32_USART_CTRL1_TDBEIEN;
}

OSAL_IRQ_HANDLER(Vector15C) {
  OSAL_IRQ_PROLOGUE();
  at32_sd_serve_interrupt(&SD6);
  OSAL_IRQ_EPILOGUE();
}
#endif

#if AT32_SERIAL_USE_UART7 || defined(__DOXYGEN__)
static void at32_sd_notify7(io_queue_t *qp) {
  (void)qp;
  UART7->ctrl1 |= AT32_USART_CTRL1_TDBEIEN;
}

OSAL_IRQ_HANDLER(Vector188) {
  OSAL_IRQ_PROLOGUE();
  at32_sd_serve_interrupt(&SD7);
  OSAL_IRQ_EPILOGUE();
}
#endif

#if AT32_SERIAL_USE_UART8 || defined(__DOXYGEN__)
static void at32_sd_notify8(io_queue_t *qp) {
  (void)qp;
  UART8->ctrl1 |= AT32_USART_CTRL1_TDBEIEN;
}

OSAL_IRQ_HANDLER(Vector18C) {
  OSAL_IRQ_PROLOGUE();
  at32_sd_serve_interrupt(&SD8);
  OSAL_IRQ_EPILOGUE();
}
#endif

#if AT32_SERIAL_USE_UART4 || defined(__DOXYGEN__)
static void at32_sd_notify4(io_queue_t *qp) {
  (void)qp;
  UART4->ctrl1 |= AT32_USART_CTRL1_TDBEIEN;
}

OSAL_IRQ_HANDLER(Vector110) {
  OSAL_IRQ_PROLOGUE();
  at32_sd_serve_interrupt(&SD4);
  OSAL_IRQ_EPILOGUE();
}
#endif

void sd_lld_init(void) {
#if AT32_SERIAL_USE_USART1
  sdObjectInit(&SD1, NULL, at32_sd_notify1);
  SD1.usart = USART1;
#endif
#if AT32_SERIAL_USE_USART2
  sdObjectInit(&SD2, NULL, at32_sd_notify2);
  SD2.usart = USART2;
#endif
#if AT32_SERIAL_USE_USART3
  sdObjectInit(&SD3, NULL, at32_sd_notify3);
  SD3.usart = USART3;
#endif
#if AT32_SERIAL_USE_UART4
  sdObjectInit(&SD4, NULL, at32_sd_notify4);
  SD4.usart = UART4;
#endif
#if AT32_SERIAL_USE_UART5
  sdObjectInit(&SD5, NULL, at32_sd_notify5);
  SD5.usart = UART5;
#endif
#if AT32_SERIAL_USE_USART6
  sdObjectInit(&SD6, NULL, at32_sd_notify6);
  SD6.usart = USART6;
#endif
#if AT32_SERIAL_USE_UART7
  sdObjectInit(&SD7, NULL, at32_sd_notify7);
  SD7.usart = UART7;
#endif
#if AT32_SERIAL_USE_UART8
  sdObjectInit(&SD8, NULL, at32_sd_notify8);
  SD8.usart = UART8;
#endif
}

void sd_lld_start(SerialDriver *sdp, const SerialConfig *config) {
  if (config == NULL) {
    config = &default_config;
  }

#if AT32_SERIAL_USE_USART1
  if (&SD1 == sdp) {
    if (sdp->state == SD_STOP) {
      crm_periph_clock_enable(CRM_USART1_PERIPH_CLOCK, TRUE);
      crm_periph_reset(CRM_USART1_PERIPH_RESET, TRUE);
      crm_periph_reset(CRM_USART1_PERIPH_RESET, FALSE);
      nvicClearPending((uint32_t)USART1_IRQn);
      nvicEnableVector((uint32_t)USART1_IRQn, AT32_SERIAL_USART1_PRIORITY);
    }
    at32_sd_configure(sdp, config);
    return;
  }
#endif

#if AT32_SERIAL_USE_USART2
  if (&SD2 == sdp) {
    if (sdp->state == SD_STOP) {
      crm_periph_clock_enable(CRM_USART2_PERIPH_CLOCK, TRUE);
      crm_periph_reset(CRM_USART2_PERIPH_RESET, TRUE);
      crm_periph_reset(CRM_USART2_PERIPH_RESET, FALSE);
      nvicClearPending((uint32_t)USART2_IRQn);
      nvicEnableVector((uint32_t)USART2_IRQn, AT32_SERIAL_USART2_PRIORITY);
    }
    at32_sd_configure(sdp, config);
    return;
  }
#endif

#if AT32_SERIAL_USE_USART3
  if (&SD3 == sdp) {
    if (sdp->state == SD_STOP) {
      crm_periph_clock_enable(CRM_USART3_PERIPH_CLOCK, TRUE);
      crm_periph_reset(CRM_USART3_PERIPH_RESET, TRUE);
      crm_periph_reset(CRM_USART3_PERIPH_RESET, FALSE);
      nvicClearPending((uint32_t)USART3_IRQn);
      nvicEnableVector((uint32_t)USART3_IRQn,
                       AT32_SERIAL_USART3_PRIORITY);
    }
    at32_sd_configure(sdp, config);
    return;
  }
#endif

#if AT32_SERIAL_USE_UART5
  if (&SD5 == sdp) {
    if (sdp->state == SD_STOP) {
      crm_periph_clock_enable(CRM_UART5_PERIPH_CLOCK, TRUE);
      crm_periph_reset(CRM_UART5_PERIPH_RESET, TRUE);
      crm_periph_reset(CRM_UART5_PERIPH_RESET, FALSE);
      nvicClearPending((uint32_t)UART5_IRQn);
      nvicEnableVector((uint32_t)UART5_IRQn, AT32_SERIAL_UART5_PRIORITY);
    }
    at32_sd_configure(sdp, config);
    return;
  }
#endif

#if AT32_SERIAL_USE_USART6
  if (&SD6 == sdp) {
    if (sdp->state == SD_STOP) {
      crm_periph_clock_enable(CRM_USART6_PERIPH_CLOCK, TRUE);
      crm_periph_reset(CRM_USART6_PERIPH_RESET, TRUE);
      crm_periph_reset(CRM_USART6_PERIPH_RESET, FALSE);
      nvicClearPending((uint32_t)USART6_IRQn);
      nvicEnableVector((uint32_t)USART6_IRQn, AT32_SERIAL_USART6_PRIORITY);
    }
    at32_sd_configure(sdp, config);
    return;
  }
#endif

#if AT32_SERIAL_USE_UART7
  if (&SD7 == sdp) {
    if (sdp->state == SD_STOP) {
      crm_periph_clock_enable(CRM_UART7_PERIPH_CLOCK, TRUE);
      crm_periph_reset(CRM_UART7_PERIPH_RESET, TRUE);
      crm_periph_reset(CRM_UART7_PERIPH_RESET, FALSE);
      nvicClearPending((uint32_t)UART7_IRQn);
      nvicEnableVector((uint32_t)UART7_IRQn, AT32_SERIAL_UART7_PRIORITY);
    }
    at32_sd_configure(sdp, config);
    return;
  }
#endif

#if AT32_SERIAL_USE_UART8
  if (&SD8 == sdp) {
    if (sdp->state == SD_STOP) {
      crm_periph_clock_enable(CRM_UART8_PERIPH_CLOCK, TRUE);
      crm_periph_reset(CRM_UART8_PERIPH_RESET, TRUE);
      crm_periph_reset(CRM_UART8_PERIPH_RESET, FALSE);
      nvicClearPending((uint32_t)UART8_IRQn);
      nvicEnableVector((uint32_t)UART8_IRQn, AT32_SERIAL_UART8_PRIORITY);
    }
    at32_sd_configure(sdp, config);
    return;
  }
#endif


#if AT32_SERIAL_USE_UART4
  if (&SD4 == sdp) {
    if (sdp->state == SD_STOP) {
      crm_periph_clock_enable(CRM_UART4_PERIPH_CLOCK, TRUE);
      crm_periph_reset(CRM_UART4_PERIPH_RESET, TRUE);
      crm_periph_reset(CRM_UART4_PERIPH_RESET, FALSE);
      nvicClearPending((uint32_t)UART4_IRQn);
      nvicEnableVector((uint32_t)UART4_IRQn,
                       AT32_SERIAL_UART4_PRIORITY);
    }
    at32_sd_configure(sdp, config);
    return;
  }
#endif

  osalSysHalt("unknown SerialDriver");
}

void sd_lld_stop(SerialDriver *sdp) {
#if AT32_SERIAL_USE_USART1
  if ((&SD1 == sdp) && (sdp->state == SD_READY)) {
    nvicDisableVector((uint32_t)USART1_IRQn);
    at32_sd_deconfigure(USART1);
    crm_periph_reset(CRM_USART1_PERIPH_RESET, TRUE);
    crm_periph_reset(CRM_USART1_PERIPH_RESET, FALSE);
    crm_periph_clock_enable(CRM_USART1_PERIPH_CLOCK, FALSE);
    return;
  }
#endif
#if AT32_SERIAL_USE_USART2
  if ((&SD2 == sdp) && (sdp->state == SD_READY)) {
    nvicDisableVector((uint32_t)USART2_IRQn);
    at32_sd_deconfigure(USART2);
    crm_periph_reset(CRM_USART2_PERIPH_RESET, TRUE);
    crm_periph_reset(CRM_USART2_PERIPH_RESET, FALSE);
    crm_periph_clock_enable(CRM_USART2_PERIPH_CLOCK, FALSE);
    return;
  }
#endif
#if AT32_SERIAL_USE_USART3
  if ((&SD3 == sdp) && (sdp->state == SD_READY)) {
    nvicDisableVector((uint32_t)USART3_IRQn);
    at32_sd_deconfigure(USART3);
    crm_periph_reset(CRM_USART3_PERIPH_RESET, TRUE);
    crm_periph_reset(CRM_USART3_PERIPH_RESET, FALSE);
    crm_periph_clock_enable(CRM_USART3_PERIPH_CLOCK, FALSE);
    return;
  }
#else
  (void)sdp;
#endif
#if AT32_SERIAL_USE_UART4
  if ((&SD4 == sdp) && (sdp->state == SD_READY)) {
    nvicDisableVector((uint32_t)UART4_IRQn);
    at32_sd_deconfigure(UART4);
    crm_periph_reset(CRM_UART4_PERIPH_RESET, TRUE);
    crm_periph_reset(CRM_UART4_PERIPH_RESET, FALSE);
    crm_periph_clock_enable(CRM_UART4_PERIPH_CLOCK, FALSE);
    return;
  }
#endif
#if AT32_SERIAL_USE_UART5
  if ((&SD5 == sdp) && (sdp->state == SD_READY)) {
    nvicDisableVector((uint32_t)UART5_IRQn);
    at32_sd_deconfigure(UART5);
    crm_periph_reset(CRM_UART5_PERIPH_RESET, TRUE);
    crm_periph_reset(CRM_UART5_PERIPH_RESET, FALSE);
    crm_periph_clock_enable(CRM_UART5_PERIPH_CLOCK, FALSE);
    return;
  }
#endif
#if AT32_SERIAL_USE_USART6
  if ((&SD6 == sdp) && (sdp->state == SD_READY)) {
    nvicDisableVector((uint32_t)USART6_IRQn);
    at32_sd_deconfigure(USART6);
    crm_periph_reset(CRM_USART6_PERIPH_RESET, TRUE);
    crm_periph_reset(CRM_USART6_PERIPH_RESET, FALSE);
    crm_periph_clock_enable(CRM_USART6_PERIPH_CLOCK, FALSE);
    return;
  }
#endif
#if AT32_SERIAL_USE_UART7
  if ((&SD7 == sdp) && (sdp->state == SD_READY)) {
    nvicDisableVector((uint32_t)UART7_IRQn);
    at32_sd_deconfigure(UART7);
    crm_periph_reset(CRM_UART7_PERIPH_RESET, TRUE);
    crm_periph_reset(CRM_UART7_PERIPH_RESET, FALSE);
    crm_periph_clock_enable(CRM_UART7_PERIPH_CLOCK, FALSE);
    return;
  }
#endif
#if AT32_SERIAL_USE_UART8
  if ((&SD8 == sdp) && (sdp->state == SD_READY)) {
    nvicDisableVector((uint32_t)UART8_IRQn);
    at32_sd_deconfigure(UART8);
    crm_periph_reset(CRM_UART8_PERIPH_RESET, TRUE);
    crm_periph_reset(CRM_UART8_PERIPH_RESET, FALSE);
    crm_periph_clock_enable(CRM_UART8_PERIPH_CLOCK, FALSE);
    return;
  }
#endif
}

#endif /* HAL_USE_SERIAL */
