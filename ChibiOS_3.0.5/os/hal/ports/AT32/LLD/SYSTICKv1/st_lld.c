/* Periodic Cortex-M SysTick implementation for AT32F435/437. */

#include "hal.h"

#if (OSAL_ST_MODE != OSAL_ST_MODE_NONE) || defined(__DOXYGEN__)

#if OSAL_ST_MODE != OSAL_ST_MODE_PERIODIC
#error "The initial AT32 system timer port supports periodic mode only"
#endif

#if (AT32_HCLK % OSAL_ST_FREQUENCY) != 0U
#error "Requested system tick frequency is not an integer HCLK divisor"
#endif

#if ((AT32_HCLK / OSAL_ST_FREQUENCY) - 1U) > 0xFFFFFFU
#error "Requested system tick period exceeds the Cortex-M SysTick range"
#endif

OSAL_IRQ_HANDLER(SysTick_Handler) {

  OSAL_IRQ_PROLOGUE();

  osalSysLockFromISR();
  osalOsTimerHandlerI();
  osalSysUnlockFromISR();

  OSAL_IRQ_EPILOGUE();
}

void st_lld_init(void) {

  SysTick->LOAD = (AT32_HCLK / OSAL_ST_FREQUENCY) - 1U;
  SysTick->VAL = 0U;
  SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                  SysTick_CTRL_ENABLE_Msk |
                  SysTick_CTRL_TICKINT_Msk;

  nvicSetSystemHandlerPriority(HANDLER_SYSTICK, AT32_ST_IRQ_PRIORITY);
}

#endif /* OSAL_ST_MODE != OSAL_ST_MODE_NONE */
