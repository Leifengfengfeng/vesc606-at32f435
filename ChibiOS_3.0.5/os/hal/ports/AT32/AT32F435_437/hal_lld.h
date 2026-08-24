/*
    Minimal ChibiOS 3 HAL port for Artery AT32F435/437.

    This file intentionally exposes only the clock definitions required by
    the first bring-up image. Peripheral LLDs are added independently after
    their AT32 behaviour has been reviewed.
*/

#ifndef _HAL_LLD_H_
#define _HAL_LLD_H_

#include "mcuconf.h"
#include "at32f435_437_conf.h"

#define HAL_IMPLEMENTS_COUNTERS TRUE

#if defined(AT32F435xx)
#define PLATFORM_NAME           "Artery AT32F435 Cortex-M4"
#elif defined(AT32F437xx)
#define PLATFORM_NAME           "Artery AT32F437 Cortex-M4"
#else
#error "AT32F435/437 device not selected"
#endif

/*
 * The initial port uses the official V2.2.6 8 MHz HEXT -> 288 MHz clock
 * recipe. Keeping the arithmetic visible makes later clock changes auditable.
 */
#if HEXT_VALUE != 8000000U
#error "The reviewed bring-up clock recipe currently requires an 8 MHz HEXT"
#endif

#define AT32_PLL_INPUT          HEXT_VALUE
#define AT32_PLL_NS             144U
#define AT32_PLL_MS             1U
#define AT32_PLL_FR_DIV         4U

#define AT32_SCLK               ((AT32_PLL_INPUT * AT32_PLL_NS) /           \
                                 (AT32_PLL_MS * AT32_PLL_FR_DIV))
#define AT32_HCLK               AT32_SCLK
#define AT32_PCLK1              (AT32_HCLK / 2U)
#define AT32_PCLK2              (AT32_HCLK / 2U)

/* AT32 timer clocks are doubled when the corresponding APB divider != 1. */
#define AT32_TMRCLK1            (AT32_PCLK1 * 2U)
#define AT32_TMRCLK2            (AT32_PCLK2 * 2U)

#if AT32_HCLK != 288000000U
#error "Unexpected AT32 bring-up HCLK"
#endif
#if (AT32_PCLK1 > 144000000U) || (AT32_PCLK2 > 144000000U)
#error "AT32 APB clock exceeds the datasheet limit"
#endif

#include "nvic.h"

#ifdef __cplusplus
extern "C" {
#endif
  void hal_lld_init(void);
  void at32_clock_init(void);
#ifdef __cplusplus
}
#endif

#endif /* _HAL_LLD_H_ */
