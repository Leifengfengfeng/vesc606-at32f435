/*
	Copyright 2024 Benjamin Vedder	benjamin@vedder.se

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

#include "pwm_servo.h"
#include "ch.h"
#include "hal.h"
#include "conf_general.h"
#include "utils.h"

#pragma GCC optimize ("Os")

// Settings
#define TIM_CLOCK			2000000 // Hz

// Private variables
static volatile bool m_is_running = false;

uint32_t pwm_servo_init(uint32_t freq_hz, float duty) {
	// Ensure that there is no overflow and that the resolution is reasonable
	utils_truncate_number_uint32(&freq_hz, TIM_CLOCK / 65000, TIM_CLOCK / 100);

	palSetPadMode(HW_ICU_GPIO, HW_ICU_PIN, PAL_MODE_ALTERNATE(HW_ICU_GPIO_AF) |
			PAL_AT32_DRIVE_STRONGER | PAL_AT32_PULL_NONE);

	HW_ICU_TIM_CLK_EN();

	tmr_reset(HW_ICU_TIMER);
	tmr_base_init(HW_ICU_TIMER,
			(uint32_t)TIM_CLOCK / (uint32_t)freq_hz,
			(AT32_TMRCLK1 / TIM_CLOCK) - 1U);
	tmr_event_sw_trigger(HW_ICU_TIMER, TMR_OVERFLOW_SWTRIG);

	utils_truncate_number(&duty, 0.0, 1.0);
	uint32_t output = (uint32_t)((float)tmr_period_value_get(HW_ICU_TIMER) * duty);
	tmr_output_config_type output_config;
	tmr_output_default_para_init(&output_config);
	output_config.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
	output_config.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
	output_config.oc_output_state = TRUE;

	if (HW_ICU_CHANNEL == ICU_CHANNEL_1) {
		tmr_output_channel_config(HW_ICU_TIMER, TMR_SELECT_CHANNEL_1, &output_config);
		tmr_output_channel_buffer_enable(HW_ICU_TIMER, TMR_SELECT_CHANNEL_1, TRUE);
		tmr_channel_value_set(HW_ICU_TIMER, TMR_SELECT_CHANNEL_1, output);
	} else if (HW_ICU_CHANNEL == ICU_CHANNEL_2) {
		tmr_output_channel_config(HW_ICU_TIMER, TMR_SELECT_CHANNEL_2, &output_config);
		tmr_output_channel_buffer_enable(HW_ICU_TIMER, TMR_SELECT_CHANNEL_2, TRUE);
		tmr_channel_value_set(HW_ICU_TIMER, TMR_SELECT_CHANNEL_2, output);
	}

	tmr_period_buffer_enable(HW_ICU_TIMER, TRUE);

	pwm_servo_set_servo_out(0.5);

	tmr_counter_enable(HW_ICU_TIMER, TRUE);

	m_is_running = true;

	return freq_hz;
}

void pwm_servo_init_servo(void) {
	pwm_servo_init(SERVO_OUT_RATE_HZ, 0.0);
}

void pwm_servo_stop(void) {
	if (m_is_running) {
		palSetPadMode(HW_ICU_GPIO, HW_ICU_PIN, PAL_MODE_INPUT);
		tmr_counter_enable(HW_ICU_TIMER, FALSE);
		tmr_reset(HW_ICU_TIMER);
	}

	m_is_running = false;
}

float pwm_servo_set_duty(float duty) {
	if (!m_is_running) {
		return -1.0;
	}

	utils_truncate_number(&duty, 0.0, 1.0);
	uint32_t period = tmr_period_value_get(HW_ICU_TIMER);
	uint32_t output = (uint32_t)((float)period * duty);

	if (HW_ICU_CHANNEL == ICU_CHANNEL_1) {
		tmr_channel_value_set(HW_ICU_TIMER, TMR_SELECT_CHANNEL_1, output);
	} else if (HW_ICU_CHANNEL == ICU_CHANNEL_2) {
		tmr_channel_value_set(HW_ICU_TIMER, TMR_SELECT_CHANNEL_2, output);
	}

	return (float)output / (float)period;

}

void pwm_servo_set_servo_out(float output) {
	if (!m_is_running) {
		return;
	}

	utils_truncate_number(&output, 0.0, 1.0);

	float us = (float)SERVO_OUT_PULSE_MIN_US + output *
			(float)(SERVO_OUT_PULSE_MAX_US - SERVO_OUT_PULSE_MIN_US);
	us *= (float)TIM_CLOCK / 1000000.0;

	if (HW_ICU_CHANNEL == ICU_CHANNEL_1) {
		tmr_channel_value_set(HW_ICU_TIMER, TMR_SELECT_CHANNEL_1, (uint32_t)us);
	} else if (HW_ICU_CHANNEL == ICU_CHANNEL_2) {
		tmr_channel_value_set(HW_ICU_TIMER, TMR_SELECT_CHANNEL_2, (uint32_t)us);
	}
}

bool pwm_servo_is_running(void) {
	return m_is_running;
}
