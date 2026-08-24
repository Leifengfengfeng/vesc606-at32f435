/* Minimal ChibiOS HAL low-level initialization for AT32F435/437. */

#include "hal.h"

/*
 * Clock sequence derived from the AT32F435/437 Firmware Library V2.2.6
 * template, not from the STM32F4 RCC implementation.
 *
 * Result with an 8 MHz crystal:
 *   SCLK/HCLK = 288 MHz, APB1/APB2 = 144 MHz.
 */
void at32_clock_init(void) {

  crm_reset();

  crm_periph_clock_enable(CRM_PWC_PERIPH_CLOCK, TRUE);
  pwc_ldo_output_voltage_set(PWC_LDO_OUTPUT_1V3);

  /* The reference manual requires the Flash clock to remain within range. */
  flash_clock_divider_set(FLASH_CLOCK_DIV_3);

  crm_clock_source_enable(CRM_CLOCK_SOURCE_HEXT, TRUE);
  if (crm_hext_stable_wait() != SUCCESS) {
    /* Do not continue with clock constants that would no longer be true. */
    while (true) {
      __NOP();
    }
  }

  crm_pll_config(CRM_PLL_SOURCE_HEXT, AT32_PLL_NS, AT32_PLL_MS,
                 CRM_PLL_FR_4);
  crm_clock_source_enable(CRM_CLOCK_SOURCE_PLL, TRUE);
  while (crm_flag_get(CRM_PLL_STABLE_FLAG) != SET) {
  }

  crm_ahb_div_set(CRM_AHB_DIV_1);
  crm_apb1_div_set(CRM_APB1_DIV_2);
  crm_apb2_div_set(CRM_APB2_DIV_2);

  /* The auto-step mechanism is required for the high-frequency transition. */
  crm_auto_step_mode_enable(TRUE);
  crm_sysclk_switch(CRM_SCLK_PLL);
  while (crm_sysclk_switch_status_get() != CRM_SCLK_PLL) {
  }
  crm_auto_step_mode_enable(FALSE);
}

void hal_lld_init(void) {

  /* .data is valid here, unlike during __early_init(). */
  system_core_clock_update();
  if (SystemCoreClock != AT32_HCLK) {
    while (true) {
      __NOP();
    }
  }
}
