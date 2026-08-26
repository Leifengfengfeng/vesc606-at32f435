/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
*/

/* Native AT32F435/437 SPI low-level driver for the ChibiOS 3 SPI API. */

#ifndef _SPI_LLD_H_
#define _SPI_LLD_H_

#if HAL_USE_SPI || defined(__DOXYGEN__)

#include "at32f435_437_conf.h"

/* STM32F4 and AT32 use the same CR1 bit positions for the VESC settings. */
#define SPI_CR1_CPHA  (1U << 0U)
#define SPI_CR1_CPOL  (1U << 1U)
#define SPI_CR1_MSTR  (1U << 2U)
#define SPI_CR1_SSI   (1U << 8U)
#define SPI_CR1_SSM   (1U << 9U)
#define SPI_CR1_DFF   (1U << 11U)

#if !defined(AT32_SPI_USE_SPI1) || defined(__DOXYGEN__)
#define AT32_SPI_USE_SPI1                  FALSE
#endif
#if !defined(AT32_SPI_USE_SPI2) || defined(__DOXYGEN__)
#define AT32_SPI_USE_SPI2                  FALSE
#endif
#if !defined(AT32_SPI_USE_SPI3) || defined(__DOXYGEN__)
#define AT32_SPI_USE_SPI3                  FALSE
#endif
#if !defined(AT32_SPI_USE_SPI4) || defined(__DOXYGEN__)
#define AT32_SPI_USE_SPI4                  FALSE
#endif

#if !defined(AT32_SPI_SPI1_IRQ_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SPI_SPI1_IRQ_PRIORITY         10U
#endif
#if !defined(AT32_SPI_SPI2_IRQ_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SPI_SPI2_IRQ_PRIORITY         10U
#endif
#if !defined(AT32_SPI_SPI3_IRQ_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SPI_SPI3_IRQ_PRIORITY         10U
#endif
#if !defined(AT32_SPI_SPI4_IRQ_PRIORITY) || defined(__DOXYGEN__)
#define AT32_SPI_SPI4_IRQ_PRIORITY         10U
#endif

#if !AT32_SPI_USE_SPI1 && !AT32_SPI_USE_SPI2 && !AT32_SPI_USE_SPI3 && !AT32_SPI_USE_SPI4
#error "SPI driver activated but no AT32 SPI peripheral assigned"
#endif

#if AT32_SPI_USE_SPI1 && !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SPI_SPI1_IRQ_PRIORITY)
#error "Invalid IRQ priority assigned to SPI1"
#endif
#if AT32_SPI_USE_SPI2 && !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SPI_SPI2_IRQ_PRIORITY)
#error "Invalid IRQ priority assigned to SPI2"
#endif
#if AT32_SPI_USE_SPI3 && !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SPI_SPI3_IRQ_PRIORITY)
#error "Invalid IRQ priority assigned to SPI3"
#endif
#if AT32_SPI_USE_SPI4 && !OSAL_IRQ_IS_VALID_PRIORITY(AT32_SPI_SPI4_IRQ_PRIORITY)
#error "Invalid IRQ priority assigned to SPI4"
#endif

typedef struct SPIDriver SPIDriver;
typedef void (*spicallback_t)(SPIDriver *spip);

typedef struct {
  spicallback_t             end_cb;
  ioportid_t                ssport;
  uint16_t                  sspad;
  uint16_t                  cr1;
} SPIConfig;

struct SPIDriver {
  spistate_t                state;
  const SPIConfig           *config;
#if SPI_USE_WAIT || defined(__DOXYGEN__)
  thread_reference_t        thread;
#endif
#if SPI_USE_MUTUAL_EXCLUSION || defined(__DOXYGEN__)
  mutex_t                   mutex;
#endif
#if defined(SPI_DRIVER_EXT_FIELDS)
  SPI_DRIVER_EXT_FIELDS
#endif
  spi_type                  *spi;
  const void                *txptr;
  void                      *rxptr;
  size_t                    txframes;
  size_t                    rxframes;
  bool                      frame16;
};

#if AT32_SPI_USE_SPI1 && !defined(__DOXYGEN__)
extern SPIDriver SPID1;
#endif
#if AT32_SPI_USE_SPI2 && !defined(__DOXYGEN__)
extern SPIDriver SPID2;
#endif
#if AT32_SPI_USE_SPI3 && !defined(__DOXYGEN__)
extern SPIDriver SPID3;
#endif
#if AT32_SPI_USE_SPI4 && !defined(__DOXYGEN__)
extern SPIDriver SPID4;
#endif

#ifdef __cplusplus
extern "C" {
#endif
  void spi_lld_init(void);
  void spi_lld_start(SPIDriver *spip);
  void spi_lld_stop(SPIDriver *spip);
  void spi_lld_select(SPIDriver *spip);
  void spi_lld_unselect(SPIDriver *spip);
  void spi_lld_ignore(SPIDriver *spip, size_t n);
  void spi_lld_exchange(SPIDriver *spip, size_t n,
                        const void *txbuf, void *rxbuf);
  void spi_lld_send(SPIDriver *spip, size_t n, const void *txbuf);
  void spi_lld_receive(SPIDriver *spip, size_t n, void *rxbuf);
  uint16_t spi_lld_polled_exchange(SPIDriver *spip, uint16_t frame);
#ifdef __cplusplus
}
#endif

#endif /* HAL_USE_SPI */
#endif /* _SPI_LLD_H_ */
