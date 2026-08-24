/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
*/

/* Native interrupt-driven AT32F435/437 SPI LLD. */

#include "hal.h"

#if HAL_USE_SPI || defined(__DOXYGEN__)

#if AT32_SPI_USE_SPI1 || defined(__DOXYGEN__)
SPIDriver SPID1;
#endif
#if AT32_SPI_USE_SPI2 || defined(__DOXYGEN__)
SPIDriver SPID2;
#endif
#if AT32_SPI_USE_SPI3 || defined(__DOXYGEN__)
SPIDriver SPID3;
#endif
#if AT32_SPI_USE_SPI4 || defined(__DOXYGEN__)
SPIDriver SPID4;
#endif

static uint16_t at32_spi_next_tx(SPIDriver *spip) {
  uint16_t data = 0xFFFFU;
  if (spip->txptr != NULL) {
    if (spip->frame16) {
      data = *(const uint16_t *)spip->txptr;
      spip->txptr = (const uint16_t *)spip->txptr + 1;
    } else {
      data = *(const uint8_t *)spip->txptr;
      spip->txptr = (const uint8_t *)spip->txptr + 1;
    }
  }
  return data;
}

static void at32_spi_store_rx(SPIDriver *spip, uint16_t data) {
  if (spip->rxptr != NULL) {
    if (spip->frame16) {
      *(uint16_t *)spip->rxptr = data;
      spip->rxptr = (uint16_t *)spip->rxptr + 1;
    } else {
      *(uint8_t *)spip->rxptr = (uint8_t)data;
      spip->rxptr = (uint8_t *)spip->rxptr + 1;
    }
  }
}

static void at32_spi_disable_irqs(SPIDriver *spip) {
  spi_i2s_interrupt_enable(spip->spi, SPI_I2S_TDBE_INT |
                          SPI_I2S_RDBF_INT | SPI_I2S_ERROR_INT, FALSE);
}

static void at32_spi_start_transfer(SPIDriver *spip, size_t n,
                                    const void *txbuf, void *rxbuf) {
  spip->txptr = txbuf;
  spip->rxptr = rxbuf;
  spip->txframes = n;
  spip->rxframes = n;

  /* Clear a stale receive word before the new full-duplex transaction. */
  if (spi_i2s_flag_get(spip->spi, SPI_I2S_RDBF_FLAG) != RESET) {
    (void)spi_i2s_data_receive(spip->spi);
  }

  spi_i2s_interrupt_enable(spip->spi, SPI_I2S_RDBF_INT |
                          SPI_I2S_ERROR_INT | SPI_I2S_TDBE_INT, TRUE);
}

static void at32_spi_serve_irq(SPIDriver *spip) {
  uint32_t status = spip->spi->sts;

  if ((status & (SPI_MMERR_FLAG | SPI_I2S_ROERR_FLAG | SPI_CCERR_FLAG)) != 0U) {
    at32_spi_disable_irqs(spip);
#if defined(SPI_DRIVER_EXT_FIELDS)
    if (spip->err_cb != NULL) {
      spip->err_cb(spip);
    } else
#endif
    {
      osalSysHalt("AT32 SPI failure");
    }
    _spi_isr_code(spip);
    return;
  }

  if ((status & SPI_I2S_RDBF_FLAG) != 0U && spip->rxframes > 0U) {
    at32_spi_store_rx(spip, spi_i2s_data_receive(spip->spi));
    spip->rxframes--;
  }

  if ((status & SPI_I2S_TDBE_FLAG) != 0U && spip->txframes > 0U) {
    spi_i2s_data_transmit(spip->spi, at32_spi_next_tx(spip));
    spip->txframes--;
    if (spip->txframes == 0U) {
      spi_i2s_interrupt_enable(spip->spi, SPI_I2S_TDBE_INT, FALSE);
    }
  }

  if (spip->rxframes == 0U) {
    at32_spi_disable_irqs(spip);
    _spi_isr_code(spip);
  }
}

#if AT32_SPI_USE_SPI1
OSAL_IRQ_HANDLER(VectorCC) {
  OSAL_IRQ_PROLOGUE();
  at32_spi_serve_irq(&SPID1);
  OSAL_IRQ_EPILOGUE();
}
#endif
#if AT32_SPI_USE_SPI2
OSAL_IRQ_HANDLER(VectorD0) {
  OSAL_IRQ_PROLOGUE();
  at32_spi_serve_irq(&SPID2);
  OSAL_IRQ_EPILOGUE();
}
#endif
#if AT32_SPI_USE_SPI3
OSAL_IRQ_HANDLER(Vector10C) {
  OSAL_IRQ_PROLOGUE();
  at32_spi_serve_irq(&SPID3);
  OSAL_IRQ_EPILOGUE();
}
#endif
#if AT32_SPI_USE_SPI4
OSAL_IRQ_HANDLER(Vector190) {
  OSAL_IRQ_PROLOGUE();
  at32_spi_serve_irq(&SPID4);
  OSAL_IRQ_EPILOGUE();
}
#endif

void spi_lld_init(void) {
#if AT32_SPI_USE_SPI1
  spiObjectInit(&SPID1);
  SPID1.spi = SPI1;
#endif
#if AT32_SPI_USE_SPI2
  spiObjectInit(&SPID2);
  SPID2.spi = SPI2;
#endif
#if AT32_SPI_USE_SPI3
  spiObjectInit(&SPID3);
  SPID3.spi = SPI3;
#endif
#if AT32_SPI_USE_SPI4
  spiObjectInit(&SPID4);
  SPID4.spi = SPI4;
#endif
}

void spi_lld_start(SPIDriver *spip) {
  if (spip->state == SPI_STOP) {
#if AT32_SPI_USE_SPI1
    if (spip == &SPID1) {
      crm_periph_clock_enable(CRM_SPI1_PERIPH_CLOCK, TRUE);
      spi_i2s_reset(SPI1);
      nvicEnableVector((uint32_t)SPI1_IRQn, AT32_SPI_SPI1_IRQ_PRIORITY);
    }
#endif
#if AT32_SPI_USE_SPI2
    if (spip == &SPID2) {
      crm_periph_clock_enable(CRM_SPI2_PERIPH_CLOCK, TRUE);
      spi_i2s_reset(SPI2);
      nvicEnableVector((uint32_t)SPI2_I2S2EXT_IRQn, AT32_SPI_SPI2_IRQ_PRIORITY);
    }
#endif
#if AT32_SPI_USE_SPI3
    if (spip == &SPID3) {
      crm_periph_clock_enable(CRM_SPI3_PERIPH_CLOCK, TRUE);
      spi_i2s_reset(SPI3);
      nvicEnableVector((uint32_t)SPI3_I2S3EXT_IRQn, AT32_SPI_SPI3_IRQ_PRIORITY);
    }
#endif
#if AT32_SPI_USE_SPI4
    if (spip == &SPID4) {
      crm_periph_clock_enable(CRM_SPI4_PERIPH_CLOCK, TRUE);
      spi_i2s_reset(SPI4);
      nvicEnableVector((uint32_t)SPI4_IRQn, AT32_SPI_SPI4_IRQ_PRIORITY);
    }
#endif
  }

  spi_enable(spip->spi, FALSE);
  spip->spi->ctrl1 = (uint32_t)spip->config->cr1 |
                     SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;
  spip->spi->ctrl2 = 0U;
  spip->frame16 = (spip->config->cr1 & SPI_CR1_DFF) != 0U;
  spi_enable(spip->spi, TRUE);
}

void spi_lld_stop(SPIDriver *spip) {
  if (spip->state != SPI_READY) {
    return;
  }

  at32_spi_disable_irqs(spip);
  spi_enable(spip->spi, FALSE);
#if AT32_SPI_USE_SPI1
  if (spip == &SPID1) {
    nvicDisableVector((uint32_t)SPI1_IRQn);
    crm_periph_clock_enable(CRM_SPI1_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_SPI_USE_SPI2
  if (spip == &SPID2) {
    nvicDisableVector((uint32_t)SPI2_I2S2EXT_IRQn);
    crm_periph_clock_enable(CRM_SPI2_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_SPI_USE_SPI3
  if (spip == &SPID3) {
    nvicDisableVector((uint32_t)SPI3_I2S3EXT_IRQn);
    crm_periph_clock_enable(CRM_SPI3_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_SPI_USE_SPI4
  if (spip == &SPID4) {
    nvicDisableVector((uint32_t)SPI4_IRQn);
    crm_periph_clock_enable(CRM_SPI4_PERIPH_CLOCK, FALSE);
  }
#endif
}

void spi_lld_select(SPIDriver *spip) {
  palClearPad(spip->config->ssport, spip->config->sspad);
}

void spi_lld_unselect(SPIDriver *spip) {
  palSetPad(spip->config->ssport, spip->config->sspad);
}

void spi_lld_ignore(SPIDriver *spip, size_t n) {
  at32_spi_start_transfer(spip, n, NULL, NULL);
}

void spi_lld_exchange(SPIDriver *spip, size_t n,
                      const void *txbuf, void *rxbuf) {
  at32_spi_start_transfer(spip, n, txbuf, rxbuf);
}

void spi_lld_send(SPIDriver *spip, size_t n, const void *txbuf) {
  at32_spi_start_transfer(spip, n, txbuf, NULL);
}

void spi_lld_receive(SPIDriver *spip, size_t n, void *rxbuf) {
  at32_spi_start_transfer(spip, n, NULL, rxbuf);
}

uint16_t spi_lld_polled_exchange(SPIDriver *spip, uint16_t frame) {
  while (spi_i2s_flag_get(spip->spi, SPI_I2S_TDBE_FLAG) == RESET) {
  }
  spi_i2s_data_transmit(spip->spi, frame);
  while (spi_i2s_flag_get(spip->spi, SPI_I2S_RDBF_FLAG) == RESET) {
  }
  return spi_i2s_data_receive(spip->spi);
}

#endif /* HAL_USE_SPI */
