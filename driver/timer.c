/*
	Copyright 2019 Benjamin Vedder	benjamin@vedder.se

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
    */

#include "timer.h"
#include "ch.h"
#include "hal.h"
#include "at32f435_437_crm.h"
#include "at32f435_437_tmr.h"

// Settings
#define TIMER_HZ					14400000U

#if (AT32_TMRCLK1 % TIMER_HZ) != 0U
#error "AT32 TMR5 clock must be an integer multiple of the VESC timer rate"
#endif

void timer_init(void) {
	crm_periph_clock_enable(CRM_TMR5_PERIPH_CLOCK, TRUE);
	tmr_reset(TMR5);
	/* TMR2/TMR5 power up in 16-bit mode on AT32; enable plus mode first. */
	tmr_32_bit_function_enable(TMR5, TRUE);
	tmr_base_init(TMR5, 0xFFFFFFFFU, (AT32_TMRCLK1 / TIMER_HZ) - 1U);
	tmr_cnt_dir_set(TMR5, TMR_COUNT_UP);
	tmr_counter_value_set(TMR5, 0U);
	tmr_counter_enable(TMR5, TRUE);
}

uint32_t timer_time_now(void) {
	return TMR5->cval;
}

float timer_seconds_elapsed_since(uint32_t time) {
	uint32_t diff = TMR5->cval - time;
	return (float)diff / (float)TIMER_HZ;
}

/**
 * Blocking sleep based on timer.
 *
 * @param seconds
 * Seconds to sleep.
 */
void timer_sleep(float seconds) {
	uint32_t start_t = TMR5->cval;

	for (;;) {
		if (timer_seconds_elapsed_since(start_t) >= seconds) {
			return;
		}
	}
}
