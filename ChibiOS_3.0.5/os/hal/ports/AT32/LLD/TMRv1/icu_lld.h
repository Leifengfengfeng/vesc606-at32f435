/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
*/

/* Native AT32F435/437 timer input-capture LLD. */

#ifndef _ICU_LLD_H_
#define _ICU_LLD_H_

#if HAL_USE_ICU || defined(__DOXYGEN__)

#include "at32f435_437_conf.h"

#if !defined(AT32_ICU_USE_TMR1) || defined(__DOXYGEN__)
#define AT32_ICU_USE_TMR1 FALSE
#endif
#if !defined(AT32_ICU_USE_TMR2) || defined(__DOXYGEN__)
#define AT32_ICU_USE_TMR2 FALSE
#endif
#if !defined(AT32_ICU_USE_TMR3) || defined(__DOXYGEN__)
#define AT32_ICU_USE_TMR3 FALSE
#endif
#if !defined(AT32_ICU_USE_TMR4) || defined(__DOXYGEN__)
#define AT32_ICU_USE_TMR4 FALSE
#endif
#if !defined(AT32_ICU_USE_TMR5) || defined(__DOXYGEN__)
#define AT32_ICU_USE_TMR5 FALSE
#endif
#if !defined(AT32_ICU_USE_TMR8) || defined(__DOXYGEN__)
#define AT32_ICU_USE_TMR8 FALSE
#endif
#if !defined(AT32_ICU_USE_TMR9) || defined(__DOXYGEN__)
#define AT32_ICU_USE_TMR9 FALSE
#endif

#if !defined(AT32_ICU_IRQ_PRIORITY) || defined(__DOXYGEN__)
#define AT32_ICU_IRQ_PRIORITY 7U
#endif

#if !AT32_ICU_USE_TMR1 && !AT32_ICU_USE_TMR2 && !AT32_ICU_USE_TMR3 && \
    !AT32_ICU_USE_TMR4 && !AT32_ICU_USE_TMR5 && !AT32_ICU_USE_TMR8 && \
    !AT32_ICU_USE_TMR9
#error "ICU driver activated but no AT32 timer assigned"
#endif

#if !OSAL_IRQ_IS_VALID_PRIORITY(AT32_ICU_IRQ_PRIORITY)
#error "Invalid AT32 ICU IRQ priority"
#endif

typedef enum {
  ICU_INPUT_ACTIVE_HIGH = 0,
  ICU_INPUT_ACTIVE_LOW = 1
} icumode_t;

typedef uint32_t icufreq_t;

typedef enum {
  ICU_CHANNEL_1 = 0,
  ICU_CHANNEL_2 = 1
} icuchannel_t;

typedef uint32_t icucnt_t;

typedef struct {
  icumode_t                 mode;
  icufreq_t                 frequency;
  icucallback_t             width_cb;
  icucallback_t             period_cb;
  icucallback_t             overflow_cb;
  icuchannel_t              channel;
  uint32_t                  dier;
} ICUConfig;

struct ICUDriver {
  icustate_t                state;
  const ICUConfig           *config;
#if defined(ICU_DRIVER_EXT_FIELDS)
  ICU_DRIVER_EXT_FIELDS
#endif
  uint32_t                  clock;
  tmr_type                  *tmr;
  volatile uint32_t         *wccrp;
  volatile uint32_t         *pccrp;
};

#define AT32_ICU_IRQ_MASK (TMR_OVF_INT | TMR_C1_INT | TMR_C2_INT |       \
                           TMR_C3_INT | TMR_C4_INT)
#define icu_lld_get_width(icup)  (*((icup)->wccrp) + 1U)
#define icu_lld_get_period(icup) (*((icup)->pccrp) + 1U)
#define icu_lld_are_notifications_enabled(icup)                           \
  ((bool)(((icup)->tmr->iden & AT32_ICU_IRQ_MASK) != 0U))

#if AT32_ICU_USE_TMR1 && !defined(__DOXYGEN__)
extern ICUDriver ICUD1;
#endif
#if AT32_ICU_USE_TMR2 && !defined(__DOXYGEN__)
extern ICUDriver ICUD2;
#endif
#if AT32_ICU_USE_TMR3 && !defined(__DOXYGEN__)
extern ICUDriver ICUD3;
#endif
#if AT32_ICU_USE_TMR4 && !defined(__DOXYGEN__)
extern ICUDriver ICUD4;
#endif
#if AT32_ICU_USE_TMR5 && !defined(__DOXYGEN__)
extern ICUDriver ICUD5;
#endif
#if AT32_ICU_USE_TMR8 && !defined(__DOXYGEN__)
extern ICUDriver ICUD8;
#endif
#if AT32_ICU_USE_TMR9 && !defined(__DOXYGEN__)
extern ICUDriver ICUD9;
#endif

#ifdef __cplusplus
extern "C" {
#endif
  void icu_lld_init(void);
  void icu_lld_start(ICUDriver *icup);
  void icu_lld_stop(ICUDriver *icup);
  void icu_lld_start_capture(ICUDriver *icup);
  bool icu_lld_wait_capture(ICUDriver *icup);
  void icu_lld_stop_capture(ICUDriver *icup);
  void icu_lld_enable_notifications(ICUDriver *icup);
  void icu_lld_disable_notifications(ICUDriver *icup);
#ifdef __cplusplus
}
#endif

#endif /* HAL_USE_ICU */
#endif /* _ICU_LLD_H_ */
