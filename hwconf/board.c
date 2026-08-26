/*
    ChibiOS - Copyright (C) 2006..2015 Giovanni Di Sirio

    Licensed under the Apache License, Version 2.0 (the "License");
    you may not use this file except in compliance with the License.
    You may obtain a copy of the License at

        http://www.apache.org/licenses/LICENSE-2.0

    Unless required by applicable law or agreed to in writing, software
    distributed under the License is distributed on an "AS IS" BASIS,
    WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
    See the License for the specific language governing permissions and
    limitations under the License.
*/

#include "hal.h"
#include "hw.h"

#if HAL_USE_PAL || defined(__DOXYGEN__)
/*
 * Preserve the reset state of every GPIO during halInit(). The selected
 * hw_*.c file owns all board pin modes and applies them in hw_init_gpio().
 */
const PALConfig pal_default_config = {
	0U,
	{{0U, 0U, 0U, 0U, 0U, 0U, 0U}}
};
#endif

void __early_init(void) {
	HW_VERY_EARLY_INIT();
	SystemInit();
	at32_clock_init();
}

#if HAL_USE_SDC || defined(__DOXYGEN__)
bool sdc_lld_is_card_inserted(SDCDriver *sdcp) {
	(void)sdcp;
	return true;
}

bool sdc_lld_is_write_protected(SDCDriver *sdcp) {
	(void)sdcp;
	return false;
}
#endif

#if HAL_USE_MMC_SPI || defined(__DOXYGEN__)
bool mmc_lld_is_card_inserted(MMCDriver *mmcp) {
	(void)mmcp;
	return true;
}

bool mmc_lld_is_write_protected(MMCDriver *mmcp) {
	(void)mmcp;
	return false;
}
#endif

void boardInit(void) {
}
