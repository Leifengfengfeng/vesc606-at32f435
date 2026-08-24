/*
	Copyright 2016 - 2022 Benjamin Vedder	benjamin@vedder.se
	Copyright 2022 Jakub Tomczak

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

#include "encoder/enc_abi.h"

#include "ch.h"
#include "hal.h"
#include "at32f435_437_conf.h"
#include "hw.h"
#include "mc_interface.h"
#include "utils_math.h"

#include <string.h>
#include <math.h>

bool enc_abi_init(ABI_config_t *cfg) {
	exint_init_type exint_init_struct;

	memset(&cfg->state, 0, sizeof(ABI_state));

	palSetPadMode(cfg->A_gpio, cfg->A_pin, PAL_MODE_ALTERNATE(cfg->tim_af));
	palSetPadMode(cfg->B_gpio, cfg->B_pin, PAL_MODE_ALTERNATE(cfg->tim_af));
	palSetPadMode(cfg->I_gpio, cfg->I_pin, PAL_MODE_INPUT_PULLUP);

	// Enable timer clock
	HW_ENC_TIM_CLK_EN();

	// Enable SCFG clock
	crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);

	tmr_encoder_mode_config(cfg->timer, TMR_ENCODER_MODE_C,
			TMR_INPUT_RISING_EDGE, TMR_INPUT_RISING_EDGE);
	tmr_period_value_set(cfg->timer, cfg->counts - 1U);

	// Filter
	tmr_input_channel_filter_set(cfg->timer, TMR_SELECT_CHANNEL_1, 6U);
	tmr_input_channel_filter_set(cfg->timer, TMR_SELECT_CHANNEL_2, 6U);
	tmr_input_channel_filter_set(cfg->timer, TMR_SELECT_CHANNEL_3, 6U);

	tmr_counter_enable(cfg->timer, TRUE);

	// Interrupt on index pulse

	// Connect EXTI Line to pin
	scfg_exint_line_config((scfg_port_source_type)cfg->exti_portsrc,
			(scfg_pins_source_type)cfg->exti_pinsrc);

	// Configure EXTI Line
	exint_default_para_init(&exint_init_struct);
	exint_init_struct.line_select = cfg->exti_line;
	exint_init_struct.line_mode = EXINT_LINE_INTERRUPT;
	exint_init_struct.line_polarity = EXINT_TRIGGER_RISING_EDGE;
	exint_init_struct.line_enable = TRUE;
	exint_init(&exint_init_struct);

	// Enable and set EXTI Line Interrupt to the highest priority
	nvicEnableVector(cfg->exti_ch, 0);

	return true;
}

void enc_abi_deinit(ABI_config_t *cfg) {
	nvicDisableVector(cfg->exti_ch);
	tmr_reset(cfg->timer);
	palSetPadMode(cfg->A_gpio, cfg->A_pin, PAL_MODE_INPUT_PULLUP);
	palSetPadMode(cfg->B_gpio, cfg->B_pin, PAL_MODE_INPUT_PULLUP);
	palSetPadMode(cfg->I_gpio, cfg->I_pin, PAL_MODE_INPUT_PULLUP);
}

float enc_abi_read_deg(ABI_config_t *cfg) {
	return ((float)cfg->timer->cval * 360.0) / (float)cfg->counts;
}

void enc_abi_pin_isr(ABI_config_t *cfg) {
	// Only reset if the pin is still high to avoid too short pulses, which
	// most likely are noise.
	__NOP();
	__NOP();
	__NOP();
	__NOP();
	if (palReadPad(cfg->I_gpio, cfg->I_pin)) {
		const unsigned int cnt = cfg->timer->cval;
		const unsigned int lim = cfg->counts / 20;

		if (cfg->state.index_found) {
			// Some plausibility filtering.
			if (cnt > (cfg->counts - lim) || cnt < lim) {
				cfg->timer->cval = 0U;
				cfg->state.bad_pulses = 0;
			} else {
				cfg->state.bad_pulses++;

				if (cfg->state.bad_pulses > 5) {
					cfg->state.index_found = 0;
				}
			}
		} else {
			cfg->timer->cval = 0U;
			cfg->state.index_found = true;
			cfg->state.bad_pulses = 0;
		}
	}
}
