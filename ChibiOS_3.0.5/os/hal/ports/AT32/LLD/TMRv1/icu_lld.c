/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
*/

/* Native AT32F435/437 timer input-capture LLD. */

#include "hal.h"

#if HAL_USE_ICU || defined(__DOXYGEN__)

#if AT32_ICU_USE_TMR1 || defined(__DOXYGEN__)
ICUDriver ICUD1;
#endif
#if AT32_ICU_USE_TMR2 || defined(__DOXYGEN__)
ICUDriver ICUD2;
#endif
#if AT32_ICU_USE_TMR3 || defined(__DOXYGEN__)
ICUDriver ICUD3;
#endif
#if AT32_ICU_USE_TMR4 || defined(__DOXYGEN__)
ICUDriver ICUD4;
#endif
#if AT32_ICU_USE_TMR5 || defined(__DOXYGEN__)
ICUDriver ICUD5;
#endif
#if AT32_ICU_USE_TMR8 || defined(__DOXYGEN__)
ICUDriver ICUD8;
#endif
#if AT32_ICU_USE_TMR9 || defined(__DOXYGEN__)
ICUDriver ICUD9;
#endif

static bool at32_icu_wait_edge(ICUDriver *icup) {
  uint32_t mask = (icup->config->channel == ICU_CHANNEL_1) ?
                  (TMR_C1_FLAG | TMR_OVF_FLAG) :
                  (TMR_C2_FLAG | TMR_OVF_FLAG);
  uint32_t status;

  osalSysUnlock();
  do {
    status = icup->tmr->ists & mask;
  } while (status == 0U);
  osalSysLock();

  tmr_flag_clear(icup->tmr, TMR_C1_FLAG | TMR_C2_FLAG | TMR_OVF_FLAG);
  return (status & TMR_OVF_FLAG) != 0U;
}

static void at32_icu_serve_interrupt(ICUDriver *icup) {
  uint32_t status = icup->tmr->ists & icup->tmr->iden & AT32_ICU_IRQ_MASK;
  tmr_flag_clear(icup->tmr, status);

  if (icup->config->channel == ICU_CHANNEL_1) {
    if ((status & TMR_C2_FLAG) != 0U) {
      _icu_isr_invoke_width_cb(icup);
    }
    if ((status & TMR_C1_FLAG) != 0U) {
      _icu_isr_invoke_period_cb(icup);
    }
  } else {
    if ((status & TMR_C1_FLAG) != 0U) {
      _icu_isr_invoke_width_cb(icup);
    }
    if ((status & TMR_C2_FLAG) != 0U) {
      _icu_isr_invoke_period_cb(icup);
    }
  }

  if ((status & TMR_OVF_FLAG) != 0U && icup->config->overflow_cb != NULL) {
    _icu_isr_invoke_overflow_cb(icup);
  }
}

#if AT32_ICU_USE_TMR1
OSAL_IRQ_HANDLER(VectorA4) {
  OSAL_IRQ_PROLOGUE(); at32_icu_serve_interrupt(&ICUD1); OSAL_IRQ_EPILOGUE();
}
OSAL_IRQ_HANDLER(VectorAC) {
  OSAL_IRQ_PROLOGUE(); at32_icu_serve_interrupt(&ICUD1); OSAL_IRQ_EPILOGUE();
}
#endif
#if AT32_ICU_USE_TMR2
OSAL_IRQ_HANDLER(VectorB0) {
  OSAL_IRQ_PROLOGUE(); at32_icu_serve_interrupt(&ICUD2); OSAL_IRQ_EPILOGUE();
}
#endif
#if AT32_ICU_USE_TMR3
OSAL_IRQ_HANDLER(VectorB4) {
  OSAL_IRQ_PROLOGUE(); at32_icu_serve_interrupt(&ICUD3); OSAL_IRQ_EPILOGUE();
}
#endif
#if AT32_ICU_USE_TMR4
OSAL_IRQ_HANDLER(VectorB8) {
  OSAL_IRQ_PROLOGUE(); at32_icu_serve_interrupt(&ICUD4); OSAL_IRQ_EPILOGUE();
}
#endif
#if AT32_ICU_USE_TMR5
OSAL_IRQ_HANDLER(Vector108) {
  OSAL_IRQ_PROLOGUE(); at32_icu_serve_interrupt(&ICUD5); OSAL_IRQ_EPILOGUE();
}
#endif
#if AT32_ICU_USE_TMR8
OSAL_IRQ_HANDLER(VectorEC) {
  OSAL_IRQ_PROLOGUE(); at32_icu_serve_interrupt(&ICUD8); OSAL_IRQ_EPILOGUE();
}
OSAL_IRQ_HANDLER(VectorF8) {
  OSAL_IRQ_PROLOGUE(); at32_icu_serve_interrupt(&ICUD8); OSAL_IRQ_EPILOGUE();
}
#endif
#if AT32_ICU_USE_TMR9
OSAL_IRQ_HANDLER(VectorA0) {
  OSAL_IRQ_PROLOGUE(); at32_icu_serve_interrupt(&ICUD9); OSAL_IRQ_EPILOGUE();
}
#endif

void icu_lld_init(void) {
#if AT32_ICU_USE_TMR1
  icuObjectInit(&ICUD1); ICUD1.tmr = TMR1;
#endif
#if AT32_ICU_USE_TMR2
  icuObjectInit(&ICUD2); ICUD2.tmr = TMR2;
#endif
#if AT32_ICU_USE_TMR3
  icuObjectInit(&ICUD3); ICUD3.tmr = TMR3;
#endif
#if AT32_ICU_USE_TMR4
  icuObjectInit(&ICUD4); ICUD4.tmr = TMR4;
#endif
#if AT32_ICU_USE_TMR5
  icuObjectInit(&ICUD5); ICUD5.tmr = TMR5;
#endif
#if AT32_ICU_USE_TMR8
  icuObjectInit(&ICUD8); ICUD8.tmr = TMR8;
#endif
#if AT32_ICU_USE_TMR9
  icuObjectInit(&ICUD9); ICUD9.tmr = TMR9;
#endif
}

static void at32_icu_enable_timer(ICUDriver *icup) {
#if AT32_ICU_USE_TMR1
  if (icup == &ICUD1) {
    crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, TRUE); tmr_reset(TMR1);
    nvicEnableVector((uint32_t)TMR1_OVF_TMR10_IRQn, AT32_ICU_IRQ_PRIORITY);
    nvicEnableVector((uint32_t)TMR1_CH_IRQn, AT32_ICU_IRQ_PRIORITY);
    icup->clock = AT32_TMRCLK2;
  }
#endif
#if AT32_ICU_USE_TMR2
  if (icup == &ICUD2) {
    crm_periph_clock_enable(CRM_TMR2_PERIPH_CLOCK, TRUE); tmr_reset(TMR2);
    nvicEnableVector((uint32_t)TMR2_GLOBAL_IRQn, AT32_ICU_IRQ_PRIORITY);
    icup->clock = AT32_TMRCLK1;
  }
#endif
#if AT32_ICU_USE_TMR3
  if (icup == &ICUD3) {
    crm_periph_clock_enable(CRM_TMR3_PERIPH_CLOCK, TRUE); tmr_reset(TMR3);
    nvicEnableVector((uint32_t)TMR3_GLOBAL_IRQn, AT32_ICU_IRQ_PRIORITY);
    icup->clock = AT32_TMRCLK1;
  }
#endif
#if AT32_ICU_USE_TMR4
  if (icup == &ICUD4) {
    crm_periph_clock_enable(CRM_TMR4_PERIPH_CLOCK, TRUE); tmr_reset(TMR4);
    nvicEnableVector((uint32_t)TMR4_GLOBAL_IRQn, AT32_ICU_IRQ_PRIORITY);
    icup->clock = AT32_TMRCLK1;
  }
#endif
#if AT32_ICU_USE_TMR5
  if (icup == &ICUD5) {
    crm_periph_clock_enable(CRM_TMR5_PERIPH_CLOCK, TRUE); tmr_reset(TMR5);
    nvicEnableVector((uint32_t)TMR5_GLOBAL_IRQn, AT32_ICU_IRQ_PRIORITY);
    icup->clock = AT32_TMRCLK1;
  }
#endif
#if AT32_ICU_USE_TMR8
  if (icup == &ICUD8) {
    crm_periph_clock_enable(CRM_TMR8_PERIPH_CLOCK, TRUE); tmr_reset(TMR8);
    nvicEnableVector((uint32_t)TMR8_OVF_TMR13_IRQn, AT32_ICU_IRQ_PRIORITY);
    nvicEnableVector((uint32_t)TMR8_CH_IRQn, AT32_ICU_IRQ_PRIORITY);
    icup->clock = AT32_TMRCLK2;
  }
#endif
#if AT32_ICU_USE_TMR9
  if (icup == &ICUD9) {
    crm_periph_clock_enable(CRM_TMR9_PERIPH_CLOCK, TRUE); tmr_reset(TMR9);
    nvicEnableVector((uint32_t)TMR1_BRK_TMR9_IRQn, AT32_ICU_IRQ_PRIORITY);
    icup->clock = AT32_TMRCLK2;
  }
#endif
}

static void at32_icu_disable_timer(ICUDriver *icup) {
#if AT32_ICU_USE_TMR1
  if (icup == &ICUD1) {
    nvicDisableVector((uint32_t)TMR1_OVF_TMR10_IRQn);
    nvicDisableVector((uint32_t)TMR1_CH_IRQn);
    crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_ICU_USE_TMR2
  if (icup == &ICUD2) {
    nvicDisableVector((uint32_t)TMR2_GLOBAL_IRQn);
    crm_periph_clock_enable(CRM_TMR2_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_ICU_USE_TMR3
  if (icup == &ICUD3) {
    nvicDisableVector((uint32_t)TMR3_GLOBAL_IRQn);
    crm_periph_clock_enable(CRM_TMR3_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_ICU_USE_TMR4
  if (icup == &ICUD4) {
    nvicDisableVector((uint32_t)TMR4_GLOBAL_IRQn);
    crm_periph_clock_enable(CRM_TMR4_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_ICU_USE_TMR5
  if (icup == &ICUD5) {
    nvicDisableVector((uint32_t)TMR5_GLOBAL_IRQn);
    crm_periph_clock_enable(CRM_TMR5_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_ICU_USE_TMR8
  if (icup == &ICUD8) {
    nvicDisableVector((uint32_t)TMR8_OVF_TMR13_IRQn);
    nvicDisableVector((uint32_t)TMR8_CH_IRQn);
    crm_periph_clock_enable(CRM_TMR8_PERIPH_CLOCK, FALSE);
  }
#endif
#if AT32_ICU_USE_TMR9
  if (icup == &ICUD9) {
    nvicDisableVector((uint32_t)TMR1_BRK_TMR9_IRQn);
    crm_periph_clock_enable(CRM_TMR9_PERIPH_CLOCK, FALSE);
  }
#endif
}

void icu_lld_start(ICUDriver *icup) {
  tmr_input_config_type input;
  uint32_t divider;

  osalDbgAssert(icup->config->channel == ICU_CHANNEL_1 ||
                icup->config->channel == ICU_CHANNEL_2, "invalid input");

  if (icup->state == ICU_STOP) {
    at32_icu_enable_timer(icup);
  } else {
    tmr_counter_enable(icup->tmr, FALSE);
    tmr_reset(icup->tmr);
  }

  divider = (icup->clock / icup->config->frequency) - 1U;
  osalDbgAssert(divider <= 0xFFFFU &&
                (divider + 1U) * icup->config->frequency == icup->clock,
                "invalid frequency");
  tmr_div_value_set(icup->tmr, divider);
  tmr_period_value_set(icup->tmr, 0xFFFFU);

  tmr_input_default_para_init(&input);
  input.input_filter_value = 0U;
  input.input_channel_select = (icup->config->channel == ICU_CHANNEL_1) ?
                               TMR_SELECT_CHANNEL_1 : TMR_SELECT_CHANNEL_2;
  input.input_mapped_select = TMR_CC_CHANNEL_MAPPED_DIRECT;
  input.input_polarity_select = (icup->config->mode == ICU_INPUT_ACTIVE_HIGH) ?
                                TMR_INPUT_RISING_EDGE : TMR_INPUT_FALLING_EDGE;
  tmr_pwm_input_config(icup->tmr, &input, TMR_CHANNEL_INPUT_DIV_1);

  if (icup->config->channel == ICU_CHANNEL_1) {
    tmr_trigger_input_select(icup->tmr, TMR_SUB_INPUT_SEL_C1DF1);
    icup->wccrp = &icup->tmr->c2dt;
    icup->pccrp = &icup->tmr->c1dt;
  } else {
    tmr_trigger_input_select(icup->tmr, TMR_SUB_INPUT_SEL_C2DF2);
    icup->wccrp = &icup->tmr->c1dt;
    icup->pccrp = &icup->tmr->c2dt;
  }
  tmr_sub_mode_select(icup->tmr, TMR_SUB_RESET_MODE);
  tmr_sub_sync_mode_set(icup->tmr, TRUE);
  icup->tmr->iden = icup->config->dier & ~AT32_ICU_IRQ_MASK;
  tmr_flag_clear(icup->tmr, TMR_OVF_FLAG | TMR_C1_FLAG | TMR_C2_FLAG);
}

void icu_lld_stop(ICUDriver *icup) {
  if (icup->state == ICU_READY) {
    tmr_counter_enable(icup->tmr, FALSE);
    icup->tmr->iden = 0U;
    tmr_flag_clear(icup->tmr, TMR_OVF_FLAG | TMR_C1_FLAG | TMR_C2_FLAG);
    at32_icu_disable_timer(icup);
  }
}

void icu_lld_start_capture(ICUDriver *icup) {
  tmr_event_sw_trigger(icup->tmr, TMR_OVERFLOW_SWTRIG);
  tmr_flag_clear(icup->tmr, TMR_OVF_FLAG | TMR_C1_FLAG | TMR_C2_FLAG);
  tmr_counter_enable(icup->tmr, TRUE);
}

bool icu_lld_wait_capture(ICUDriver *icup) {
  if (icup->state == ICU_WAITING && at32_icu_wait_edge(icup)) {
    return true;
  }
  return at32_icu_wait_edge(icup);
}

void icu_lld_stop_capture(ICUDriver *icup) {
  tmr_counter_enable(icup->tmr, FALSE);
  icup->tmr->iden &= ~AT32_ICU_IRQ_MASK;
}

void icu_lld_enable_notifications(ICUDriver *icup) {
  uint32_t iden = icup->tmr->iden;
  if ((iden & AT32_ICU_IRQ_MASK) != 0U) {
    return;
  }

  tmr_flag_clear(icup->tmr, TMR_OVF_FLAG | TMR_C1_FLAG | TMR_C2_FLAG);
  if (icup->config->channel == ICU_CHANNEL_1) {
    iden |= TMR_C1_INT;
    if (icup->config->width_cb != NULL) iden |= TMR_C2_INT;
  } else {
    iden |= TMR_C2_INT;
    if (icup->config->width_cb != NULL) iden |= TMR_C1_INT;
  }
  if (icup->config->overflow_cb != NULL) iden |= TMR_OVF_INT;
  icup->tmr->iden = iden;
}

void icu_lld_disable_notifications(ICUDriver *icup) {
  icup->tmr->iden &= ~AT32_ICU_IRQ_MASK;
}

#endif /* HAL_USE_ICU */
