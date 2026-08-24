/* Keep the first AT32 image intentionally small: PAL plus system timer only. */

#ifndef _AT32_BRINGUP_HALCONF_WRAPPER_H_
#define _AT32_BRINGUP_HALCONF_WRAPPER_H_

#include "mcuconf.h"

#define HAL_USE_PAL                         TRUE
#define HAL_USE_ADC                         FALSE
#define HAL_USE_CAN                         FALSE
#define HAL_USE_DAC                         FALSE
#define HAL_USE_EXT                         FALSE
#define HAL_USE_GPT                         FALSE
#define HAL_USE_I2C                         FALSE
#define HAL_USE_I2S                         FALSE
#define HAL_USE_ICU                         FALSE
#define HAL_USE_MAC                         FALSE
#define HAL_USE_MMC_SPI                     FALSE
#define HAL_USE_PWM                         FALSE
#define HAL_USE_RTC                         FALSE
#define HAL_USE_SDC                         FALSE
#define HAL_USE_SERIAL                      FALSE
#define HAL_USE_SERIAL_USB                  FALSE
#define HAL_USE_SPI                         FALSE
#define HAL_USE_UART                        FALSE
#define HAL_USE_USB                         FALSE

/* Reuse the generic ChibiOS option defaults after fixing driver selection. */
#include "../../halconf.h"

#endif /* _AT32_BRINGUP_HALCONF_WRAPPER_H_ */
