/*
	Copyright 2016 - 2022 Benjamin Vedder	benjamin@vedder.se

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

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "mcpwm_foc.h"
#include "mcpwm.h"
#include "mc_interface.h"
#include "ch.h"
#include "hal.h"
#include "at32f435_437_adc.h"
#include "at32f435_437_crm.h"
#include "at32f435_437_dma.h"
#include "at32f435_437_tmr.h"
#include "digital_filter.h"
#include "utils_math.h"
#include "utils_sys.h"
#include "ledpwm.h"
#include "terminal.h"
#include "encoder/encoder.h"
#include "commands.h"
#include "timeout.h"
#include "timer.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include "virtual_motor.h"
#include "foc_math.h"

#define MCPWM_FOC_PWM_PIN_MODE (PAL_AT32_MODE_MUX | PAL_AT32_OTYPE_PUSHPULL | \
								PAL_AT32_DRIVE_STRONGER | PAL_AT32_PULL_NONE | PAL_AT32_MUX(1U))
#define MCPWM_FOC_ADC_CAL_TIMEOUT 2880000U
#define MCPWM_FOC_ADC_IRQ_PRIORITY 5U
#define MCPWM_FOC_TIMER_IRQ_PRIORITY 6U
#define MCPWM_FOC_DEADTIME_REG 0x85U /* 479.17 ns at 288 MHz */

/*
 * Variable switching-frequency scheduler.
 * 0: Keep the configured foc_f_zv frequency (default).
 * 1: Enable the speed-based scheduler below.
 */
#ifndef VAR_FSW
#define VAR_FSW 0
#endif

#if (VAR_FSW != 0) && (VAR_FSW != 1)
#error "VAR_FSW must be 0 or 1"
#endif

#if VAR_FSW
#define VAR_F_SW_MODE 1 /* 1: stepped schedule, 2: linear schedule */
#endif

// Private variables
static volatile bool m_dccal_done = false;
static volatile float m_last_adc_isr_duration;
static volatile bool m_init_done = false;
static volatile motor_all_state_t m_motor_1;
#ifdef HW_HAS_DUAL_MOTORS
static volatile motor_all_state_t m_motor_2;
#endif
static volatile int m_isr_motor = 0;
static volatile float m_var_f_sw_freq;
#if VAR_FSW
static float m_n_fsw = 0.0f;			  // 滤波后的 RPM，用于开关频率调度 (基于 PLL 输出)
static volatile float m_fsw_target = 0.0f; // 由档位表映射得到的目标开关频率（在下周期生效）
static const float FSW_SCHED_TAU = 0.02f; // 20 ms 调度时间常数（可按需改为 0.03f）
static volatile bool m_is_measurement = false;
#endif

// Private functions
static void control_current(motor_all_state_t *motor, float dt);
static void update_valpha_vbeta(motor_all_state_t *motor, float mod_alpha, float mod_beta);
static void stop_pwm_hw(motor_all_state_t *motor);
static void start_pwm_hw(motor_all_state_t *motor);
static void full_brake_hw(motor_all_state_t *motor);
static void terminal_plot_hfi(int argc, const char **argv);
static void timer_update(motor_all_state_t *motor, float dt);
static void hfi_update(volatile motor_all_state_t *motor, float dt);

// Threads
static THD_WORKING_AREA(timer_thread_wa, 512);
static THD_FUNCTION(timer_thread, arg);
static volatile bool timer_thd_stop;

static THD_WORKING_AREA(hfi_thread_wa, 512);
static THD_FUNCTION(hfi_thread, arg);
static volatile bool hfi_thd_stop;

static THD_WORKING_AREA(pid_thread_wa, 256);
static THD_FUNCTION(pid_thread, arg);
static volatile bool pid_thd_stop;

// Macros
#ifdef HW_HAS_3_SHUNTS
#define TIMER_UPDATE_DUTY_M1(duty1, duty2, duty3) \
	TMR1->ctrl1_bit.ovfen = TRUE;                 \
	TMR1->c1dt = duty1;                           \
	TMR1->c2dt = duty2;                           \
	TMR1->c3dt = duty3;                           \
	TMR1->ctrl1_bit.ovfen = FALSE;

#define TIMER_UPDATE_DUTY_M2(duty1, duty2, duty3) \
	TMR8->ctrl1_bit.ovfen = TRUE;                 \
	TMR8->c1dt = duty1;                           \
	TMR8->c2dt = duty2;                           \
	TMR8->c3dt = duty3;                           \
	TMR8->ctrl1_bit.ovfen = FALSE;
#else
#define TIMER_UPDATE_DUTY_M1(duty1, duty2, duty3) \
	TMR1->ctrl1_bit.ovfen = TRUE;                 \
	TMR1->c1dt = duty1;                           \
	TMR1->c2dt = duty3;                           \
	TMR1->c3dt = duty2;                           \
	TMR1->ctrl1_bit.ovfen = FALSE;
#define TIMER_UPDATE_DUTY_M2(duty1, duty2, duty3) \
	TMR8->ctrl1_bit.ovfen = TRUE;                 \
	TMR8->c1dt = duty1;                           \
	TMR8->c2dt = duty3;                           \
	TMR8->c3dt = duty2;                           \
	TMR8->ctrl1_bit.ovfen = FALSE;
#endif

#define TIMER_UPDATE_SAMP(samp) \
	TMR2->c2dt = (samp / 2);

#define TIMER_UPDATE_SAMP_TOP_M1(samp, top) \
	TMR1->ctrl1_bit.ovfen = TRUE;           \
	TMR2->ctrl1_bit.ovfen = TRUE;           \
	TMR1->pr = top;                         \
	TMR2->c2dt = samp / 2;                  \
	TMR1->ctrl1_bit.ovfen = FALSE;          \
	TMR2->ctrl1_bit.ovfen = FALSE;
#define TIMER_UPDATE_SAMP_TOP_M2(samp, top) \
	TMR8->ctrl1_bit.ovfen = TRUE;           \
	TMR2->ctrl1_bit.ovfen = TRUE;           \
	TMR8->pr = top;                         \
	TMR2->c2dt = samp / 2;                  \
	TMR8->ctrl1_bit.ovfen = FALSE;          \
	TMR2->ctrl1_bit.ovfen = FALSE;

// #define M_MOTOR: For single motor compilation, expands to &m_motor_1.
// For dual motors, expands to &m_motor_1 or _2, depending on is_second_motor.
#ifdef HW_HAS_DUAL_MOTORS
#define M_MOTOR(is_second_motor) (is_second_motor ? &m_motor_2 : &m_motor_1)
#else
#define M_MOTOR(is_second_motor) (((void)is_second_motor), &m_motor_1)
#endif

static void update_hfi_samples(foc_hfi_samples samples, volatile motor_all_state_t *motor)
{
	utils_sys_lock_cnt();

	memset((void *)&motor->m_hfi, 0, sizeof(motor->m_hfi));
	switch (samples)
	{
	case HFI_SAMPLES_8:
		motor->m_hfi.samples = 8;
		motor->m_hfi.table_fact = 4;
		motor->m_hfi.fft_bin0_func = utils_fft8_bin0;
		motor->m_hfi.fft_bin1_func = utils_fft8_bin1;
		motor->m_hfi.fft_bin2_func = utils_fft8_bin2;
		break;

	case HFI_SAMPLES_16:
		motor->m_hfi.samples = 16;
		motor->m_hfi.table_fact = 2;
		motor->m_hfi.fft_bin0_func = utils_fft16_bin0;
		motor->m_hfi.fft_bin1_func = utils_fft16_bin1;
		motor->m_hfi.fft_bin2_func = utils_fft16_bin2;
		break;

	case HFI_SAMPLES_32:
		motor->m_hfi.samples = 32;
		motor->m_hfi.table_fact = 1;
		motor->m_hfi.fft_bin0_func = utils_fft32_bin0;
		motor->m_hfi.fft_bin1_func = utils_fft32_bin1;
		motor->m_hfi.fft_bin2_func = utils_fft32_bin2;
		break;
	}

	utils_sys_unlock_cnt();
}

#pragma GCC push_options
#pragma GCC optimize("Os")

static bool adc_wait_ready(adc_type *adc)
{
	uint32_t timeout = MCPWM_FOC_ADC_CAL_TIMEOUT;

	while ((adc_flag_get(adc, ADC_RDY_FLAG) == RESET) && (timeout > 0U))
	{
		timeout--;
	}

	return timeout > 0U;
}

static bool adc_calibrate(adc_type *adc)
{
	uint32_t timeout = MCPWM_FOC_ADC_CAL_TIMEOUT;

	adc_calibration_init(adc);
	while (adc_calibration_init_status_get(adc) && (timeout > 0U))
	{
		timeout--;
	}
	if (timeout == 0U)
	{
		return false;
	}

	timeout = MCPWM_FOC_ADC_CAL_TIMEOUT;
	adc_calibration_start(adc);
	while (adc_calibration_status_get(adc) && (timeout > 0U))
	{
		timeout--;
	}

	return timeout > 0U;
}

static void timer_reinit(int f_zv)
{
	utils_sys_lock_cnt();
	tmr_output_config_type pwm_output;
	tmr_output_config_type sample_output;
	tmr_brkdt_config_type brkdt;
	uint32_t top = SYSTEM_CORE_CLOCK / (uint32_t)f_zv;

	/* Disconnect the bridge pins while the advanced timer is being reset. */
	palSetPadMode(GPIOA, 8U, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 9U, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 10U, PAL_MODE_INPUT);
	palSetPadMode(GPIOB, 13U, PAL_MODE_INPUT);
	palSetPadMode(GPIOB, 14U, PAL_MODE_INPUT);
	palSetPadMode(GPIOB, 15U, PAL_MODE_INPUT);

	nvicDisableVector((uint32_t)TMR2_GLOBAL_IRQn);
	crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_TMR2_PERIPH_CLOCK, TRUE);
#if defined(HW_HAS_DUAL_MOTORS) || defined(HW_HAS_DUAL_PARALLEL)
	crm_periph_clock_enable(CRM_TMR8_PERIPH_CLOCK, TRUE);
#endif
	tmr_reset(TMR1);
	tmr_reset(TMR2);
#if defined(HW_HAS_DUAL_MOTORS) || defined(HW_HAS_DUAL_PARALLEL)
	tmr_reset(TMR8);
#endif

	tmr_base_init(TMR1, top, 0U);
	tmr_cnt_dir_set(TMR1, TMR_COUNT_TWO_WAY_1);
	tmr_repetition_counter_set(TMR1, 0U);

	tmr_output_default_para_init(&pwm_output);
	pwm_output.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
	pwm_output.oc_output_state = TRUE;
	pwm_output.occ_output_state = TRUE;
#ifndef INVERTED_TOP_DRIVER_INPUT
	pwm_output.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
#else
	pwm_output.oc_polarity = TMR_OUTPUT_ACTIVE_LOW;
#endif
#ifndef INVERTED_BOTTOM_DRIVER_INPUT
	pwm_output.occ_polarity = TMR_OUTPUT_ACTIVE_HIGH;
#else
	pwm_output.occ_polarity = TMR_OUTPUT_ACTIVE_LOW;
#endif
	pwm_output.oc_idle_state = TRUE;
	pwm_output.occ_idle_state = TRUE;
	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_1, &pwm_output);
	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_2, &pwm_output);
	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_3, &pwm_output);
	tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, top / 2U);
	tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_2, top / 2U);
	tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_3, top / 2U);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_buffer_enable(TMR1, TRUE);
	tmr_period_buffer_enable(TMR1, TRUE);

#if defined(HW_HAS_DUAL_MOTORS) || defined(HW_HAS_DUAL_PARALLEL)
	tmr_base_init(TMR8, top, 0U);
	tmr_cnt_dir_set(TMR8, TMR_COUNT_TWO_WAY_1);
	tmr_repetition_counter_set(TMR8, 0U);
	tmr_output_channel_config(TMR8, TMR_SELECT_CHANNEL_1, &pwm_output);
	tmr_output_channel_config(TMR8, TMR_SELECT_CHANNEL_2, &pwm_output);
	tmr_output_channel_config(TMR8, TMR_SELECT_CHANNEL_3, &pwm_output);
	tmr_channel_value_set(TMR8, TMR_SELECT_CHANNEL_1, top / 2U);
	tmr_channel_value_set(TMR8, TMR_SELECT_CHANNEL_2, top / 2U);
	tmr_channel_value_set(TMR8, TMR_SELECT_CHANNEL_3, top / 2U);
	tmr_output_channel_buffer_enable(TMR8, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_output_channel_buffer_enable(TMR8, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_output_channel_buffer_enable(TMR8, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_buffer_enable(TMR8, TRUE);
	tmr_period_buffer_enable(TMR8, TRUE);
#endif

	tmr_brkdt_default_para_init(&brkdt);
	brkdt.deadtime = MCPWM_FOC_DEADTIME_REG;
	brkdt.auto_output_enable = FALSE;
	brkdt.fcsoen_state = TRUE;
	brkdt.fcsodis_state = TRUE;
	brkdt.wp_level = TMR_WP_OFF;
#ifdef HW_USE_BRK
	brkdt.brk_enable = TRUE;
#ifdef BRK_HIGH
	brkdt.brk_polarity = TMR_BRK_INPUT_ACTIVE_HIGH;
#else
	brkdt.brk_polarity = TMR_BRK_INPUT_ACTIVE_LOW;
#endif
#else
	brkdt.brk_enable = FALSE;
#ifdef BRK_HIGH
	brkdt.brk_polarity = TMR_BRK_INPUT_ACTIVE_LOW;
#else
	brkdt.brk_polarity = TMR_BRK_INPUT_ACTIVE_HIGH;
#endif
#endif
	tmr_brkdt_config(TMR1, &brkdt);
#if defined(HW_HAS_DUAL_MOTORS) || defined(HW_HAS_DUAL_PARALLEL)
	tmr_brkdt_config(TMR8, &brkdt);
#endif

	tmr_base_init(TMR2, 0xFFFFU, 0U);
	tmr_cnt_dir_set(TMR2, TMR_COUNT_UP);
	tmr_output_default_para_init(&sample_output);
	sample_output.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
	sample_output.oc_output_state = TRUE;
	sample_output.occ_output_state = FALSE;
	sample_output.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
	sample_output.oc_idle_state = FALSE;
	tmr_output_channel_config(TMR2, TMR_SELECT_CHANNEL_2, &sample_output);
	tmr_channel_value_set(TMR2, TMR_SELECT_CHANNEL_2,
						  MCPWM_FOC_CURRENT_SAMP_OFFSET / 2U);
	tmr_output_channel_buffer_enable(TMR2, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_buffer_enable(TMR2, TRUE);
	tmr_period_buffer_enable(TMR2, TRUE);
	tmr_channel_enable(TMR2, TMR_SELECT_CHANNEL_2, TRUE);

	/* Preserve the upstream master/slave topology. In dual-motor builds TMR1
	 * starts TMR8 and TMR8 overflow resets the ADC sampling timer. */
#if defined(HW_HAS_DUAL_MOTORS) || defined(HW_HAS_DUAL_PARALLEL)
	tmr_primary_mode_select(TMR1, TMR_PRIMARY_SEL_ENABLE);
	tmr_sub_sync_mode_set(TMR1, TRUE);
	tmr_trigger_input_select(TMR8, TMR_SUB_INPUT_SEL_IS0);
	tmr_sub_mode_select(TMR8, TMR_SUB_TRIGGER_MODE);
	tmr_primary_mode_select(TMR8, TMR_PRIMARY_SEL_OVERFLOW);
	tmr_trigger_input_select(TMR2, TMR_SUB_INPUT_SEL_IS1);
	tmr_sub_mode_select(TMR2, TMR_SUB_RESET_MODE);
#else
	tmr_primary_mode_select(TMR1, TMR_PRIMARY_SEL_OVERFLOW);
	tmr_sub_sync_mode_set(TMR1, TRUE);
	tmr_trigger_input_select(TMR2, TMR_SUB_INPUT_SEL_IS0);
	tmr_sub_mode_select(TMR2, TMR_SUB_RESET_MODE);
#endif
	tmr_counter_value_set(TMR1, 0U);
	tmr_counter_value_set(TMR2, 0U);
#if defined(HW_HAS_DUAL_MOTORS)
	tmr_counter_value_set(TMR8, top);
#elif defined(HW_HAS_DUAL_PARALLEL)
	tmr_counter_value_set(TMR8, 0U);
#endif
	tmr_event_sw_trigger(TMR1, TMR_OVERFLOW_SWTRIG);
	tmr_event_sw_trigger(TMR2, TMR_OVERFLOW_SWTRIG);
#if defined(HW_HAS_DUAL_MOTORS) || defined(HW_HAS_DUAL_PARALLEL)
	tmr_event_sw_trigger(TMR8, TMR_OVERFLOW_SWTRIG);
#endif

	/* Force a safe bridge state before exposing the timer outputs on GPIO. */
	stop_pwm_hw((motor_all_state_t *)&m_motor_1);
#ifdef HW_HAS_DUAL_MOTORS
	stop_pwm_hw((motor_all_state_t *)&m_motor_2);
#endif
	tmr_output_enable(TMR1, TRUE);
#if defined(HW_HAS_DUAL_MOTORS) || defined(HW_HAS_DUAL_PARALLEL)
	tmr_output_enable(TMR8, TRUE);
#endif
	tmr_counter_enable(TMR1, TRUE);
	tmr_counter_enable(TMR2, TRUE);
#if defined(HW_HAS_DUAL_MOTORS) || defined(HW_HAS_DUAL_PARALLEL)
	tmr_counter_enable(TMR8, TRUE);
#endif
	palSetPadMode(GPIOA, 8U, MCPWM_FOC_PWM_PIN_MODE);
	palSetPadMode(GPIOA, 9U, MCPWM_FOC_PWM_PIN_MODE);
	palSetPadMode(GPIOA, 10U, MCPWM_FOC_PWM_PIN_MODE);
	palSetPadMode(GPIOB, 13U, MCPWM_FOC_PWM_PIN_MODE);
	palSetPadMode(GPIOB, 14U, MCPWM_FOC_PWM_PIN_MODE);
	palSetPadMode(GPIOB, 15U, MCPWM_FOC_PWM_PIN_MODE);

	tmr_flag_clear(TMR2, TMR_C2_FLAG);
	tmr_interrupt_enable(TMR2, TMR_C2_INT, TRUE);
	utils_sys_unlock_cnt();

	nvicEnableVector((uint32_t)TMR2_GLOBAL_IRQn, MCPWM_FOC_TIMER_IRQ_PRIORITY);
}

static void init_audio_state(volatile mc_audio_state *s)
{
	memset((void *)s, 0, sizeof(mc_audio_state));

	s->mode = MC_AUDIO_OFF;
	for (int i = 0; i < MC_AUDIO_CHANNELS; i++)
	{
		s->table[i] = utils_tab_sin_32_1;
		s->table_len[i] = 32;
		s->table_voltage[i] = 0.0;
		s->table_freq[i] = 1000.0;
		s->table_pos[i] = 0.0;
	}
}

void mcpwm_foc_init(mc_configuration *conf_m1, mc_configuration *conf_m2)
{
	utils_sys_lock_cnt();

#ifndef HW_HAS_DUAL_MOTORS
	(void)conf_m2;
#endif

	m_init_done = false;

	m_var_f_sw_freq = conf_m1->foc_f_zv;
#if VAR_FSW
	m_n_fsw = 0.0f;
	m_fsw_target = 0.0f;
	m_is_measurement = false;
#endif

	memset((void *)&m_motor_1, 0, sizeof(motor_all_state_t));
	m_isr_motor = 0;

	m_motor_1.m_conf = conf_m1;
	m_motor_1.m_state = MC_STATE_OFF;
	m_motor_1.m_control_mode = CONTROL_MODE_NONE;
	m_motor_1.m_hall_dt_diff_last = 1.0;
	m_motor_1.m_hall_dt_diff_now = 1.0;
	m_motor_1.m_ang_hall_int_prev = -1;
	foc_precalc_values((motor_all_state_t *)&m_motor_1);
	update_hfi_samples(m_motor_1.m_conf->foc_hfi_samples, &m_motor_1);
	init_audio_state(&m_motor_1.m_audio);

#ifdef HW_HAS_DUAL_MOTORS
	memset((void *)&m_motor_2, 0, sizeof(motor_all_state_t));
	m_motor_2.m_conf = conf_m2;
	m_motor_2.m_state = MC_STATE_OFF;
	m_motor_2.m_control_mode = CONTROL_MODE_NONE;
	m_motor_2.m_hall_dt_diff_last = 1.0;
	m_motor_2.m_hall_dt_diff_now = 1.0;
	m_motor_2.m_ang_hall_int_prev = -1;
	foc_precalc_values((motor_all_state_t *)&m_motor_2);
	update_hfi_samples(m_motor_2.m_conf->foc_hfi_samples, &m_motor_2);
	init_audio_state(&m_motor_2.m_audio);
#endif

	virtual_motor_init(conf_m1);

	adc_common_config_type adc_common;
	adc_base_config_type adc_base;
	dma_init_type dma;

	crm_periph_clock_enable(CRM_DMA1_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_ADC2_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_ADC3_PERIPH_CLOCK, TRUE);
	adc_reset();

	dma_reset(DMA1_CHANNEL1);
	dma_default_para_init(&dma);
	dma.buffer_size = HW_ADC_CHANNELS;
	dma.direction = DMA_DIR_PERIPHERAL_TO_MEMORY;
	dma.memory_base_addr = (uint32_t)&ADC_Value[0];
	dma.memory_data_width = DMA_MEMORY_DATA_WIDTH_HALFWORD;
	dma.memory_inc_enable = TRUE;
	dma.peripheral_base_addr = (uint32_t)&ADCCOM->codt;
	dma.peripheral_data_width = DMA_PERIPHERAL_DATA_WIDTH_HALFWORD;
	dma.peripheral_inc_enable = FALSE;
	dma.priority = DMA_PRIORITY_HIGH;
	dma.loop_mode_enable = TRUE;
	dma_init(DMA1_CHANNEL1, &dma);
	dmamux_enable(DMA1, TRUE);
	dmamux_init(DMA1MUX_CHANNEL1, DMAMUX_DMAREQ_ID_ADC1);
	dma_flag_clear(DMA1_GL1_FLAG);
	dma_interrupt_enable(DMA1_CHANNEL1, DMA_FDT_INT, TRUE);
	dma_interrupt_enable(DMA1_CHANNEL1, DMA_DTERR_INT, TRUE);

	adc_common_default_para_init(&adc_common);
	adc_common.combine_mode = ADC_ORDINARY_SMLT_ONLY_TWOSLAVE_MODE;
	adc_common.div = ADC_HCLK_DIV_4;
	adc_common.common_dma_mode = ADC_COMMON_DMAMODE_1;
	adc_common.common_dma_request_repeat_state = TRUE;
	adc_common.sampling_interval = ADC_SAMPLING_INTERVAL_5CYCLES;
	adc_common.tempervintrv_state = TRUE;
	adc_common.vbat_state = FALSE;
	adc_common_config(&adc_common);

	adc_base_default_para_init(&adc_base);
	adc_base.sequence_mode = TRUE;
	adc_base.repeat_mode = FALSE;
	adc_base.data_align = ADC_RIGHT_ALIGNMENT;
	adc_base.ordinary_channel_length = HW_ADC_NBR_CONV;
	adc_base_config(ADC1, &adc_base);
	adc_base_config(ADC2, &adc_base);
	adc_base_config(ADC3, &adc_base);
	adc_resolution_set(ADC1, ADC_RESOLUTION_12B);
	adc_resolution_set(ADC2, ADC_RESOLUTION_12B);
	adc_resolution_set(ADC3, ADC_RESOLUTION_12B);

	adc_ordinary_conversion_trigger_set(ADC1, ADC_ORDINARY_TRIG_TMR2CH2,
										ADC_ORDINARY_TRIG_EDGE_FALLING);
	adc_ordinary_conversion_trigger_set(ADC2, ADC_ORDINARY_TRIG_TMR2CH2,
										ADC_ORDINARY_TRIG_EDGE_NONE);
	adc_ordinary_conversion_trigger_set(ADC3, ADC_ORDINARY_TRIG_TMR2CH2,
										ADC_ORDINARY_TRIG_EDGE_NONE);
	adc_preempt_conversion_trigger_set(ADC1, ADC_PREEMPT_TRIG_TMR1CH4,
									   ADC_PREEMPT_TRIG_EDGE_NONE);
	adc_preempt_conversion_trigger_set(ADC2, ADC_PREEMPT_TRIG_TMR1CH4,
									   ADC_PREEMPT_TRIG_EDGE_NONE);
	adc_preempt_conversion_trigger_set(ADC3, ADC_PREEMPT_TRIG_TMR1CH4,
									   ADC_PREEMPT_TRIG_EDGE_NONE);

	adc_dma_mode_enable(ADC1, FALSE);
	adc_dma_mode_enable(ADC2, FALSE);
	adc_dma_mode_enable(ADC3, FALSE);
	adc_dma_request_repeat_enable(ADC1, FALSE);
	adc_dma_request_repeat_enable(ADC2, FALSE);
	adc_dma_request_repeat_enable(ADC3, FALSE);
	adc_interrupt_enable(ADC1, ADC_OCCO_INT, TRUE);
	adc_interrupt_enable(ADC2, ADC_OCCO_INT, TRUE);
	adc_interrupt_enable(ADC3, ADC_OCCO_INT, TRUE);
	hw_setup_adc_channels();

	adc_enable(ADC1, TRUE);
	adc_enable(ADC2, TRUE);
	adc_enable(ADC3, TRUE);
	if (!adc_wait_ready(ADC1) || !adc_wait_ready(ADC2) ||
		!adc_wait_ready(ADC3) || !adc_calibrate(ADC1) ||
		!adc_calibrate(ADC2) || !adc_calibrate(ADC3))
	{
		adc_enable(ADC1, FALSE);
		adc_enable(ADC2, FALSE);
		adc_enable(ADC3, FALSE);
		utils_sys_unlock_cnt();
		return;
	}

	adc_flag_clear(ADC1, ADC_OCCO_FLAG);
	adc_flag_clear(ADC2, ADC_OCCO_FLAG);
	adc_flag_clear(ADC3, ADC_OCCO_FLAG);
	dma_flag_clear(DMA1_GL1_FLAG);
	nvicEnableVector((uint32_t)DMA1_Channel1_IRQn,
					 MCPWM_FOC_ADC_IRQ_PRIORITY);
	nvicEnableVector((uint32_t)ADC1_2_3_IRQn,
					 MCPWM_FOC_ADC_IRQ_PRIORITY + 1U);
	dma_channel_enable(DMA1_CHANNEL1, TRUE);

	timer_reinit((int)m_motor_1.m_conf->foc_f_zv);

	stop_pwm_hw((motor_all_state_t *)&m_motor_1);
#ifdef HW_HAS_DUAL_MOTORS
	stop_pwm_hw((motor_all_state_t *)&m_motor_2);
#endif

	utils_sys_unlock_cnt();

	CURRENT_FILTER_ON();
	CURRENT_FILTER_ON_M2();
	ENABLE_GATE();
	DCCAL_OFF();
#ifdef HW_USE_ALTERNATIVE_DC_CAL
	m_dccal_done = true;
#else
	if (m_motor_1.m_conf->foc_offsets_cal_mode & (1 << 0))
	{
		systime_t cal_start_time = chVTGetSystemTimeX();
		float cal_start_timeout = 10.0;

		// Wait for input voltage to rise above minimum voltage
		while (mc_interface_get_input_voltage_filtered() < m_motor_1.m_conf->l_min_vin)
		{
			chThdSleepMilliseconds(1);
			if (UTILS_AGE_S(cal_start_time) >= cal_start_timeout)
			{
				m_dccal_done = true;
				break;
			}
		}

		// Wait for input voltage to settle
		if (!m_dccal_done)
		{
			float v_in_last = mc_interface_get_input_voltage_filtered();
			systime_t v_in_stable_time = chVTGetSystemTimeX();
			while (UTILS_AGE_S(v_in_stable_time) < 2.0)
			{
				chThdSleepMilliseconds(1);

				float v_in_now = mc_interface_get_input_voltage_filtered();
				if (fabsf(v_in_now - v_in_last) > 1.5)
				{
					v_in_last = v_in_now;
					v_in_stable_time = chVTGetSystemTimeX();
				}

				if (UTILS_AGE_S(cal_start_time) >= cal_start_timeout)
				{
					m_dccal_done = true;
					break;
				}
			}
		}

		// Wait for fault codes to go away
		if (!m_dccal_done)
		{
			while ((mc_interface_get_fault() != FAULT_CODE_NONE) &&
				   (mc_interface_get_fault() != FAULT_CODE_OVER_TEMP_MOTOR))
			{

				chThdSleepMilliseconds(1);

				if (UTILS_AGE_S(cal_start_time) >= cal_start_timeout)
				{
					m_dccal_done = true;
					break;
				}
			}
		}

		if (!m_dccal_done)
		{
			m_motor_1.m_conf->foc_offsets_voltage[0] = MCCONF_FOC_OFFSETS_VOLTAGE_0;
			m_motor_1.m_conf->foc_offsets_voltage[1] = MCCONF_FOC_OFFSETS_VOLTAGE_1;
			m_motor_1.m_conf->foc_offsets_voltage[2] = MCCONF_FOC_OFFSETS_VOLTAGE_2;

			m_motor_1.m_conf->foc_offsets_voltage_undriven[0] = MCCONF_FOC_OFFSETS_VOLTAGE_UNDRIVEN_0;
			m_motor_1.m_conf->foc_offsets_voltage_undriven[1] = MCCONF_FOC_OFFSETS_VOLTAGE_UNDRIVEN_1;
			m_motor_1.m_conf->foc_offsets_voltage_undriven[2] = MCCONF_FOC_OFFSETS_VOLTAGE_UNDRIVEN_2;

			m_motor_1.m_conf->foc_offsets_current[0] = MCCONF_FOC_OFFSETS_CURRENT_0;
			m_motor_1.m_conf->foc_offsets_current[1] = MCCONF_FOC_OFFSETS_CURRENT_1;
			m_motor_1.m_conf->foc_offsets_current[2] = MCCONF_FOC_OFFSETS_CURRENT_2;

#ifdef HW_HAS_DUAL_MOTORS
			m_motor_2.m_conf->foc_offsets_voltage[0] = MCCONF_FOC_OFFSETS_VOLTAGE_0;
			m_motor_2.m_conf->foc_offsets_voltage[1] = MCCONF_FOC_OFFSETS_VOLTAGE_1;
			m_motor_2.m_conf->foc_offsets_voltage[2] = MCCONF_FOC_OFFSETS_VOLTAGE_2;

			m_motor_2.m_conf->foc_offsets_voltage_undriven[0] = MCCONF_FOC_OFFSETS_VOLTAGE_UNDRIVEN_0;
			m_motor_2.m_conf->foc_offsets_voltage_undriven[1] = MCCONF_FOC_OFFSETS_VOLTAGE_UNDRIVEN_1;
			m_motor_2.m_conf->foc_offsets_voltage_undriven[2] = MCCONF_FOC_OFFSETS_VOLTAGE_UNDRIVEN_2;

			m_motor_2.m_conf->foc_offsets_current[0] = MCCONF_FOC_OFFSETS_CURRENT_0;
			m_motor_2.m_conf->foc_offsets_current[1] = MCCONF_FOC_OFFSETS_CURRENT_1;
			m_motor_2.m_conf->foc_offsets_current[2] = MCCONF_FOC_OFFSETS_CURRENT_2;
#endif

			mcpwm_foc_dc_cal(false);
		}
	}
	else
	{
		m_dccal_done = true;
	}
#endif
	// Start threads
	timer_thd_stop = false;
	chThdCreateStatic(timer_thread_wa, sizeof(timer_thread_wa), NORMALPRIO, timer_thread, NULL);

	hfi_thd_stop = false;
	chThdCreateStatic(hfi_thread_wa, sizeof(hfi_thread_wa), NORMALPRIO, hfi_thread, NULL);

	pid_thd_stop = false;
	chThdCreateStatic(pid_thread_wa, sizeof(pid_thread_wa), NORMALPRIO, pid_thread, NULL);

	// Check if the system has resumed from IWDG reset and generate fault if it has. This can be used to
	// tell if some frozen thread caused a watchdog reset. Note that this also will trigger after running
	// the bootloader and after the reset command.
	if (timeout_had_IWDG_reset())
	{
		mc_interface_fault_stop(FAULT_CODE_BOOTING_FROM_WATCHDOG_RESET, false, false);
	}

	terminal_register_command_callback(
		"foc_plot_hfi_en",
		"Enable HFI plotting. 0: off, 1: DFT, 2: Raw",
		"[en]",
		terminal_plot_hfi);

	m_init_done = true;
}

void mcpwm_foc_deinit(void)
{
	if (!m_init_done)
	{
		return;
	}

	m_init_done = false;

	timer_thd_stop = true;
	while (timer_thd_stop)
	{
		chThdSleepMilliseconds(1);
	}

	hfi_thd_stop = true;
	while (hfi_thd_stop)
	{
		chThdSleepMilliseconds(1);
	}

	pid_thd_stop = true;
	while (pid_thd_stop)
	{
		chThdSleepMilliseconds(1);
	}

	nvicDisableVector((uint32_t)TMR2_GLOBAL_IRQn);
	nvicDisableVector((uint32_t)DMA1_Channel1_IRQn);
	nvicDisableVector((uint32_t)ADC1_2_3_IRQn);
	tmr_interrupt_enable(TMR2, TMR_C2_INT, FALSE);
	tmr_counter_enable(TMR2, FALSE);
	dma_channel_enable(DMA1_CHANNEL1, FALSE);
	adc_enable(ADC1, FALSE);
	adc_enable(ADC2, FALSE);
	adc_enable(ADC3, FALSE);
	tmr_output_enable(TMR1, FALSE);
	tmr_counter_enable(TMR1, FALSE);
	palSetPadMode(GPIOA, 8U, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 9U, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 10U, PAL_MODE_INPUT);
	palSetPadMode(GPIOB, 13U, PAL_MODE_INPUT);
	palSetPadMode(GPIOB, 14U, PAL_MODE_INPUT);
	palSetPadMode(GPIOB, 15U, PAL_MODE_INPUT);
	tmr_reset(TMR1);
	tmr_reset(TMR2);
	adc_reset();
	dma_reset(DMA1_CHANNEL1);
}

static volatile motor_all_state_t *get_motor_now(void)
{
#ifdef HW_HAS_DUAL_MOTORS
	return mc_interface_motor_now() == 1 ? &m_motor_1 : &m_motor_2;
#else
	return &m_motor_1;
#endif
}

bool mcpwm_foc_init_done(void)
{
	return m_init_done;
}

void mcpwm_foc_set_configuration(mc_configuration *configuration)
{
	get_motor_now()->m_conf = configuration;
	foc_precalc_values((motor_all_state_t *)get_motor_now());
	m_var_f_sw_freq = configuration->foc_f_zv;
#if VAR_FSW
	m_n_fsw = 0.0f;
	m_fsw_target = 0.0f;
#endif

	// Below we check if anything in the configuration changed that requires stopping the motor.

	uint32_t top = SYSTEM_CORE_CLOCK / (int)configuration->foc_f_zv;
	if (TMR1->pr != top)
	{
#ifdef HW_HAS_DUAL_MOTORS
		m_motor_1.m_control_mode = CONTROL_MODE_NONE;
		m_motor_1.m_state = MC_STATE_OFF;
		stop_pwm_hw((motor_all_state_t *)&m_motor_1);

		m_motor_2.m_control_mode = CONTROL_MODE_NONE;
		m_motor_2.m_state = MC_STATE_OFF;
		stop_pwm_hw((motor_all_state_t *)&m_motor_2);

		timer_reinit((int)configuration->foc_f_zv);
#else
		get_motor_now()->m_control_mode = CONTROL_MODE_NONE;
		get_motor_now()->m_state = MC_STATE_OFF;
		stop_pwm_hw((motor_all_state_t *)get_motor_now());
		TIMER_UPDATE_SAMP_TOP_M1(MCPWM_FOC_CURRENT_SAMP_OFFSET, top);
#ifdef HW_HAS_DUAL_PARALLEL
		TIMER_UPDATE_SAMP_TOP_M2(MCPWM_FOC_CURRENT_SAMP_OFFSET, top);
#endif
#endif
	}

	if (((1 << get_motor_now()->m_conf->foc_hfi_samples) * 8) != get_motor_now()->m_hfi.samples)
	{
		get_motor_now()->m_control_mode = CONTROL_MODE_NONE;
		get_motor_now()->m_state = MC_STATE_OFF;
		stop_pwm_hw((motor_all_state_t *)get_motor_now());
		update_hfi_samples(get_motor_now()->m_conf->foc_hfi_samples, get_motor_now());
	}

	virtual_motor_set_configuration(configuration);
}

mc_state mcpwm_foc_get_state(void)
{
	return get_motor_now()->m_state;
}

mc_control_mode mcpwm_foc_control_mode(void)
{
	return get_motor_now()->m_control_mode;
}

bool mcpwm_foc_is_dccal_done(void)
{
	return m_dccal_done;
}

/**
 * Get the current motor used in the mcpwm ISR
 *
 * @return
 * 0: Not in ISR
 * 1: Motor 1
 * 2: Motor 2
 */
int mcpwm_foc_isr_motor(void)
{
	return m_isr_motor;
}

/**
 * Switch off all FETs.
 */
void mcpwm_foc_stop_pwm(bool is_second_motor)
{
	motor_all_state_t *motor = (motor_all_state_t *)M_MOTOR(is_second_motor);

	motor->m_control_mode = CONTROL_MODE_NONE;
	motor->m_state = MC_STATE_OFF;
	stop_pwm_hw(motor);
}

/**
 * Use duty cycle control. Absolute values less than MCPWM_MIN_DUTY_CYCLE will
 * stop the motor.
 *
 * @param dutyCycle
 * The duty cycle to use
 */
void mcpwm_foc_set_duty(float dutyCycle)
{
	get_motor_now()->m_control_mode = CONTROL_MODE_DUTY;
	get_motor_now()->m_duty_cycle_set = dutyCycle;

	if (get_motor_now()->m_state != MC_STATE_RUNNING)
	{
		get_motor_now()->m_motor_released = false;
		get_motor_now()->m_state = MC_STATE_RUNNING;
	}
}

/**
 * Use duty cycle control. Absolute values less than MCPWM_MIN_DUTY_CYCLE will
 * stop the motor.
 *
 * WARNING: This function does not use ramping. A too large step with a large motor
 * can destroy hardware.
 *
 * @param dutyCycle
 * The duty cycle to use.
 */
void mcpwm_foc_set_duty_noramp(float dutyCycle)
{
	// TODO: Actually do this without ramping
	mcpwm_foc_set_duty(dutyCycle);
}

/**
 * Use PID rpm control. Note that this value has to be multiplied by half of
 * the number of motor poles.
 *
 * @param rpm
 * The electrical RPM goal value to use.
 */
void mcpwm_foc_set_pid_speed(float rpm)
{
	volatile motor_all_state_t *motor = get_motor_now();

	if (motor->m_conf->s_pid_ramp_erpms_s > 0.0)
	{
		if (motor->m_control_mode != CONTROL_MODE_SPEED ||
			motor->m_state != MC_STATE_RUNNING)
		{
			motor->m_speed_pid_set_rpm = mcpwm_foc_get_rpm();
		}

		motor->m_speed_command_rpm = rpm;
	}
	else
	{
		motor->m_speed_pid_set_rpm = rpm;
	}

	motor->m_control_mode = CONTROL_MODE_SPEED;

	if (motor->m_state != MC_STATE_RUNNING &&
		fabsf(rpm) >= motor->m_conf->s_pid_min_erpm)
	{
		motor->m_motor_released = false;
		motor->m_state = MC_STATE_RUNNING;
	}
}

/**
 * Use PID position control. Note that this only works when encoder support
 * is enabled.
 *
 * @param pos
 * The desired position of the motor in degrees.

 */
void mcpwm_foc_set_pid_pos(float pos)
{
	get_motor_now()->m_control_mode = CONTROL_MODE_POS;
	get_motor_now()->m_pos_pid_set = pos;

	if (get_motor_now()->m_state != MC_STATE_RUNNING)
	{
		get_motor_now()->m_motor_released = false;
		get_motor_now()->m_state = MC_STATE_RUNNING;
	}
}

/**
 * Use current control and specify a goal current to use. The sign determines
 * the direction of the torque. Absolute values less than
 * conf->cc_min_current will release the motor.
 *
 * @param current
 * The current to use.
 */
void mcpwm_foc_set_current(float current)
{
	volatile motor_all_state_t *motor = get_motor_now();

	motor->m_control_mode = CONTROL_MODE_CURRENT;
	motor->m_iq_set = current;
	motor->m_id_set = 0;

	if (fabsf(current) < motor->m_conf->cc_min_current)
	{
		return;
	}

	if (motor->m_state != MC_STATE_RUNNING)
	{
		motor->m_motor_released = false;
		motor->m_state = MC_STATE_RUNNING;
	}
}

void mcpwm_foc_release_motor(void)
{
	get_motor_now()->m_control_mode = CONTROL_MODE_CURRENT;
	get_motor_now()->m_iq_set = 0.0;
	get_motor_now()->m_id_set = 0.0;
	get_motor_now()->m_motor_released = true;
}

/**
 * Brake the motor with a desired current. Absolute values less than
 * conf->cc_min_current will release the motor.
 *
 * @param current
 * The current to use. Positive and negative values give the same effect.
 */
void mcpwm_foc_set_brake_current(float current)
{
	get_motor_now()->m_control_mode = CONTROL_MODE_CURRENT_BRAKE;
	get_motor_now()->m_iq_set = current;

	if (fabsf(current) < get_motor_now()->m_conf->cc_min_current)
	{
		return;
	}

	if (get_motor_now()->m_state != MC_STATE_RUNNING)
	{
		get_motor_now()->m_motor_released = false;
		get_motor_now()->m_state = MC_STATE_RUNNING;
	}
}

/**
 * Apply a fixed static current vector in open loop to emulate an electric
 * handbrake.
 *
 * @param current
 * The brake current to use.
 */
void mcpwm_foc_set_handbrake(float current)
{
	get_motor_now()->m_control_mode = CONTROL_MODE_HANDBRAKE;
	get_motor_now()->m_iq_set = current;

	if (fabsf(current) < get_motor_now()->m_conf->cc_min_current)
	{
		return;
	}

	if (get_motor_now()->m_state != MC_STATE_RUNNING)
	{
		get_motor_now()->m_motor_released = false;
		get_motor_now()->m_state = MC_STATE_RUNNING;
	}
}

/**
 * Produce an openloop rotating current.
 *
 * @param current
 * The current to use.
 *
 * @param rpm
 * The RPM to use.
 *
 */
void mcpwm_foc_set_openloop_current(float current, float rpm)
{
	utils_truncate_number(&current, -get_motor_now()->m_conf->l_current_max * get_motor_now()->m_conf->l_current_max_scale,
						  get_motor_now()->m_conf->l_current_max * get_motor_now()->m_conf->l_current_max_scale);

	get_motor_now()->m_control_mode = CONTROL_MODE_OPENLOOP;
	get_motor_now()->m_iq_set = current;
	get_motor_now()->m_openloop_speed = RPM2RADPS_f(rpm);

	if (fabsf(current) < get_motor_now()->m_conf->cc_min_current)
	{
		return;
	}

	if (get_motor_now()->m_state != MC_STATE_RUNNING)
	{
		get_motor_now()->m_motor_released = false;
		get_motor_now()->m_state = MC_STATE_RUNNING;
	}
}

/**
 * Produce an openloop current at a fixed phase.
 *
 * @param current
 * The current to use.
 *
 * @param phase
 * The phase to use in degrees, range [0.0 360.0]
 */
void mcpwm_foc_set_openloop_phase(float current, float phase)
{
	utils_truncate_number(&current, -get_motor_now()->m_conf->l_current_max * get_motor_now()->m_conf->l_current_max_scale,
						  get_motor_now()->m_conf->l_current_max * get_motor_now()->m_conf->l_current_max_scale);

	get_motor_now()->m_control_mode = CONTROL_MODE_OPENLOOP_PHASE;
	get_motor_now()->m_id_set = current;
	get_motor_now()->m_iq_set = 0;

	get_motor_now()->m_openloop_phase = DEG2RAD_f(phase);
	utils_norm_angle_rad((float *)&get_motor_now()->m_openloop_phase);

	if (fabsf(current) < get_motor_now()->m_conf->cc_min_current)
	{
		return;
	}

	if (get_motor_now()->m_state != MC_STATE_RUNNING)
	{
		get_motor_now()->m_motor_released = false;
		get_motor_now()->m_state = MC_STATE_RUNNING;
	}
}

/**
 * Get current offsets,
 * this is used by the virtual motor to save the current offsets,
 * when it is connected
 */
void mcpwm_foc_get_current_offsets(
	volatile float *curr0_offset,
	volatile float *curr1_offset,
	volatile float *curr2_offset,
	bool is_second_motor)
{
	volatile motor_all_state_t *motor = M_MOTOR(is_second_motor);
	*curr0_offset = motor->m_conf->foc_offsets_current[0];
	*curr1_offset = motor->m_conf->foc_offsets_current[1];
	*curr2_offset = motor->m_conf->foc_offsets_current[2];
}

/**
 * Set current offsets values,
 * this is used by the virtual motor to set the previously saved offsets back,
 * when it is disconnected
 */
void mcpwm_foc_set_current_offsets(volatile float curr0_offset,
								   volatile float curr1_offset,
								   volatile float curr2_offset)
{
	get_motor_now()->m_conf->foc_offsets_current[0] = curr0_offset;
	get_motor_now()->m_conf->foc_offsets_current[1] = curr1_offset;
	get_motor_now()->m_conf->foc_offsets_current[2] = curr2_offset;
}

void mcpwm_foc_get_voltage_offsets(
	float *v0_offset,
	float *v1_offset,
	float *v2_offset,
	bool is_second_motor)
{
	volatile motor_all_state_t *motor = M_MOTOR(is_second_motor);
	*v0_offset = motor->m_conf->foc_offsets_voltage[0];
	*v1_offset = motor->m_conf->foc_offsets_voltage[1];
	*v2_offset = motor->m_conf->foc_offsets_voltage[2];
}

void mcpwm_foc_get_voltage_offsets_undriven(
	float *v0_offset,
	float *v1_offset,
	float *v2_offset,
	bool is_second_motor)
{
	volatile motor_all_state_t *motor = M_MOTOR(is_second_motor);
	*v0_offset = motor->m_conf->foc_offsets_voltage_undriven[0];
	*v1_offset = motor->m_conf->foc_offsets_voltage_undriven[1];
	*v2_offset = motor->m_conf->foc_offsets_voltage_undriven[2];
}

void mcpwm_foc_get_currents_adc(
	float *ph0,
	float *ph1,
	float *ph2,
	bool is_second_motor)
{
	volatile motor_all_state_t *motor = M_MOTOR(is_second_motor);
	*ph0 = motor->m_currents_adc[0];
	*ph1 = motor->m_currents_adc[1];
	*ph2 = motor->m_currents_adc[2];
}

/**
 * Produce an openloop rotating voltage.
 *
 * @param dutyCycle
 * The duty cycle to use.
 *
 * @param rpm
 * The RPM to use.
 */
void mcpwm_foc_set_openloop_duty(float dutyCycle, float rpm)
{
	get_motor_now()->m_control_mode = CONTROL_MODE_OPENLOOP_DUTY;
	get_motor_now()->m_duty_cycle_set = dutyCycle;
	get_motor_now()->m_openloop_speed = RPM2RADPS_f(rpm);

	if (get_motor_now()->m_state != MC_STATE_RUNNING)
	{
		get_motor_now()->m_motor_released = false;
		get_motor_now()->m_state = MC_STATE_RUNNING;
	}
}

/**
 * Produce an openloop voltage at a fixed phase.
 *
 * @param dutyCycle
 * The duty cycle to use.
 *
 * @param phase
 * The phase to use in degrees, range [0.0 360.0]
 */
void mcpwm_foc_set_openloop_duty_phase(float dutyCycle, float phase)
{
	get_motor_now()->m_control_mode = CONTROL_MODE_OPENLOOP_DUTY_PHASE;
	get_motor_now()->m_duty_cycle_set = dutyCycle;
	get_motor_now()->m_openloop_phase = DEG2RAD_f(phase);
	utils_norm_angle_rad((float *)&get_motor_now()->m_openloop_phase);

	if (get_motor_now()->m_state != MC_STATE_RUNNING)
	{
		get_motor_now()->m_motor_released = false;
		get_motor_now()->m_state = MC_STATE_RUNNING;
	}
}

float mcpwm_foc_get_duty_cycle_set(void)
{
	return get_motor_now()->m_duty_cycle_set;
}

float mcpwm_foc_get_duty_cycle_now(void)
{
	return get_motor_now()->m_motor_state.duty_now;
}

float mcpwm_foc_get_pid_speed_set(void)
{
	return get_motor_now()->m_speed_command_rpm;
}

float mcpwm_foc_get_pid_pos_set(void)
{
	return get_motor_now()->m_pos_pid_set;
}

float mcpwm_foc_get_pid_pos_now(void)
{
	return get_motor_now()->m_pos_pid_now;
}

/**
 * Get the current switching frequency.
 *
 * @return
 * The switching frequency in Hz.
 */
float mcpwm_foc_get_switching_frequency_now(void)
{
	return m_var_f_sw_freq;
}

/**
 * Get the current sampling frequency.
 *
 * @return
 * The sampling frequency in Hz.
 */
float mcpwm_foc_get_sampling_frequency_now(void)
{
#ifdef HW_HAS_PHASE_SHUNTS
	if (get_motor_now()->m_conf->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7)
	{
		return m_var_f_sw_freq;
	}
	else
	{
		return m_var_f_sw_freq / 2.0;
	}
#else
	return m_var_f_sw_freq / 2.0;
#endif
}

/**
 * Returns Ts used for virtual motor sync
 */
float mcpwm_foc_get_ts(void)
{
#ifdef HW_HAS_PHASE_SHUNTS
	if (get_motor_now()->m_conf->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7)
	{
		return (1.0 / m_var_f_sw_freq);
	}
	else
	{
		return (1.0 / (m_var_f_sw_freq / 2.0));
	}
#else
	return (1.0 / m_var_f_sw_freq);
#endif
}

bool mcpwm_foc_is_using_encoder(void)
{
	return get_motor_now()->m_using_encoder;
}

void mcpwm_foc_get_observer_state(float *x1, float *x2)
{
	volatile motor_all_state_t *motor = get_motor_now();
	*x1 = motor->m_observer_state.x1;
	*x2 = motor->m_observer_state.x2;
}

/**
 * Set current off delay. Prevent the current controller from switching off modulation
 * for target currents < cc_min_current for this amount of time.
 */
void mcpwm_foc_set_current_off_delay(float delay_sec)
{
	if (get_motor_now()->m_current_off_delay < delay_sec)
	{
		get_motor_now()->m_current_off_delay = delay_sec;
	}
}

float mcpwm_foc_get_tot_current_motor(bool is_second_motor)
{
	volatile motor_all_state_t *motor = M_MOTOR(is_second_motor);
	return SIGN(motor->m_motor_state.i_bus) * motor->m_motor_state.i_abs;
}

float mcpwm_foc_get_tot_current_filtered_motor(bool is_second_motor)
{
	volatile motor_all_state_t *motor = M_MOTOR(is_second_motor);
	return SIGN(motor->m_motor_state.i_bus) * motor->m_motor_state.i_abs_filter;
}

float mcpwm_foc_get_tot_current_in_motor(bool is_second_motor)
{
	return M_MOTOR(is_second_motor)->m_motor_state.i_bus;
}

float mcpwm_foc_get_tot_current_in_filtered_motor(bool is_second_motor)
{
	// TODO: Filter current?
	return M_MOTOR(is_second_motor)->m_motor_state.i_bus;
}

float mcpwm_foc_get_abs_motor_current_motor(bool is_second_motor)
{
	return M_MOTOR(is_second_motor)->m_motor_state.i_abs;
}

float mcpwm_foc_get_abs_motor_current_filtered_motor(bool is_second_motor)
{
	return M_MOTOR(is_second_motor)->m_motor_state.i_abs_filter;
}

mc_state mcpwm_foc_get_state_motor(bool is_second_motor)
{
	return M_MOTOR(is_second_motor)->m_state;
}

/**
 * Calculate the current RPM of the motor. This is a signed value and the sign
 * depends on the direction the motor is rotating in. Note that this value has
 * to be divided by half the number of motor poles.
 *
 * @return
 * The RPM value.
 */
float mcpwm_foc_get_rpm(void)
{
	return RADPS2RPM_f(get_motor_now()->m_pll_speed);
	//	return get_motor_now()->m_speed_est_fast * RADPS2RPM_f;
}

/**
 * Same as above, but uses the fast and noisier estimator.
 */
float mcpwm_foc_get_rpm_fast(void)
{
	return RADPS2RPM_f(get_motor_now()->m_speed_est_fast);
}

/**
 * Same as above, but uses the faster and noisier estimator.
 */
float mcpwm_foc_get_rpm_faster(void)
{
	return RADPS2RPM_f(get_motor_now()->m_speed_est_faster);
}

/**
 * Get the motor current. The sign of this value will
 * represent whether the motor is drawing (positive) or generating
 * (negative) current. This is the q-axis current which produces torque.
 *
 * @return
 * The motor current.
 */
float mcpwm_foc_get_tot_current(void)
{
	volatile motor_all_state_t *motor = get_motor_now();
	return SIGN(motor->m_motor_state.vq * motor->m_motor_state.iq) * motor->m_motor_state.i_abs;
}

/**
 * Get the filtered motor current. The sign of this value will
 * represent whether the motor is drawing (positive) or generating
 * (negative) current. This is the q-axis current which produces torque.
 *
 * @return
 * The filtered motor current.
 */
float mcpwm_foc_get_tot_current_filtered(void)
{
	volatile motor_all_state_t *motor = get_motor_now();
	return SIGN(motor->m_motor_state.vq * motor->m_motor_state.iq_filter) * motor->m_motor_state.i_abs_filter;
}

/**
 * Get the magnitude of the motor current, which includes both the
 * D and Q axis.
 *
 * @return
 * The magnitude of the motor current.
 */
float mcpwm_foc_get_abs_motor_current(void)
{
	return get_motor_now()->m_motor_state.i_abs;
}

/**
 * Get the magnitude of the motor current unbalance
 *
 * @return
 * The magnitude of the phase currents unbalance.
 */
float mcpwm_foc_get_abs_motor_current_unbalance(void)
{
	return get_motor_now()->m_curr_unbalance * FAC_CURRENT;
}

/**
 * Get the magnitude of the motor voltage.
 *
 * @return
 * The magnitude of the motor voltage.
 */
float mcpwm_foc_get_abs_motor_voltage(void)
{
	const float vd_tmp = get_motor_now()->m_motor_state.vd;
	const float vq_tmp = get_motor_now()->m_motor_state.vq;
	return NORM2_f(vd_tmp, vq_tmp);
}

/**
 * Get the filtered magnitude of the motor current, which includes both the
 * D and Q axis.
 *
 * @return
 * The magnitude of the motor current.
 */
float mcpwm_foc_get_abs_motor_current_filtered(void)
{
	return get_motor_now()->m_motor_state.i_abs_filter;
}

/**
 * Get the motor current. The sign of this value represents the direction
 * in which the motor generates torque.
 *
 * @return
 * The motor current.
 */
float mcpwm_foc_get_tot_current_directional(void)
{
	return get_motor_now()->m_motor_state.iq;
}

/**
 * Get the filtered motor current. The sign of this value represents the
 * direction in which the motor generates torque.
 *
 * @return
 * The filtered motor current.
 */
float mcpwm_foc_get_tot_current_directional_filtered(void)
{
	return get_motor_now()->m_motor_state.iq_filter;
}

/**
 * Get the direct axis motor current.
 *
 * @return
 * The D axis current.
 */
float mcpwm_foc_get_id(void)
{
	return get_motor_now()->m_motor_state.id;
}

/**
 * Get the quadrature axis motor current.
 *
 * @return
 * The Q axis current.
 */
float mcpwm_foc_get_iq(void)
{
	return get_motor_now()->m_motor_state.iq;
}

float mcpwm_foc_get_id_set(void)
{
	return get_motor_now()->m_id_set;
}

float mcpwm_foc_get_iq_set(void)
{
	return get_motor_now()->m_iq_set;
}

/**
 * Get the filtered direct axis motor current.
 *
 * @return
 * The D axis current.
 */
float mcpwm_foc_get_id_filter(void)
{
	return get_motor_now()->m_motor_state.id_filter;
}

/**
 * Get the filtered quadrature axis motor current.
 *
 * @return
 * The Q axis current.
 */
float mcpwm_foc_get_iq_filter(void)
{
	return get_motor_now()->m_motor_state.iq_filter;
}

/**
 * Get the input current to the motor controller.
 *
 * @return
 * The input current.
 */
float mcpwm_foc_get_tot_current_in(void)
{
	return get_motor_now()->m_motor_state.i_bus;
}

/**
 * Get the filtered input current to the motor controller.
 *
 * @return
 * The filtered input current.
 */
float mcpwm_foc_get_tot_current_in_filtered(void)
{
	return get_motor_now()->m_motor_state.i_bus; // TODO: Calculate filtered current?
}

/**
 * Set the number of steps the motor has rotated. This number is signed and
 * becomes a negative when the motor is rotating backwards.
 *
 * @param steps
 * New number of steps will be set after this call.
 *
 * @return
 * The previous tachometer value in motor steps. The number of motor revolutions will
 * be this number divided by (3 * MOTOR_POLE_NUMBER).
 */
int mcpwm_foc_set_tachometer_value(int steps)
{
	int val = get_motor_now()->m_tachometer;
	get_motor_now()->m_tachometer = steps;
	return val;
}

/**
 * Read the number of steps the motor has rotated. This number is signed and
 * will return a negative number when the motor is rotating backwards.
 *
 * @param reset
 * If true, the tachometer counter will be reset after this call.
 *
 * @return
 * The tachometer value in motor steps. The number of motor revolutions will
 * be this number divided by (3 * MOTOR_POLE_NUMBER).
 */
int mcpwm_foc_get_tachometer_value(bool reset)
{
	int val = get_motor_now()->m_tachometer;

	if (reset)
	{
		get_motor_now()->m_tachometer = 0;
	}

	return val;
}

/**
 * Read the absolute number of steps the motor has rotated.
 *
 * @param reset
 * If true, the tachometer counter will be reset after this call.
 *
 * @return
 * The tachometer value in motor steps. The number of motor revolutions will
 * be this number divided by (3 * MOTOR_POLE_NUMBER).
 */
int mcpwm_foc_get_tachometer_abs_value(bool reset)
{
	int val = get_motor_now()->m_tachometer_abs;

	if (reset)
	{
		get_motor_now()->m_tachometer_abs = 0;
	}

	return val;
}

float mcpwm_foc_get_phase(void)
{
	float angle = RAD2DEG_f(get_motor_now()->m_motor_state.phase);
	utils_norm_angle(&angle);
	return angle;
}

float mcpwm_foc_get_phase_observer(void)
{
	float angle = RAD2DEG_f(get_motor_now()->m_phase_now_observer);
	utils_norm_angle(&angle);
	return angle;
}

float mcpwm_foc_get_phase_bemf(void)
{
	float phase_bemf = RAD2DEG_f(atan2f(mcpwm_foc_get_v_beta(), mcpwm_foc_get_v_alpha()));
	phase_bemf -= 90.0;
	utils_norm_angle(&phase_bemf);
	return phase_bemf;
}

float mcpwm_foc_get_phase_encoder(void)
{
	float angle = RAD2DEG_f(get_motor_now()->m_phase_now_encoder);
	utils_norm_angle(&angle);
	return angle;
}

float mcpwm_foc_get_phase_hall(void)
{
	float angle = RAD2DEG_f(get_motor_now()->m_ang_hall_rate_limited);
	utils_norm_angle(&angle);
	return angle;
}

float mcpwm_foc_get_vd(void)
{
	return get_motor_now()->m_motor_state.vd;
}

float mcpwm_foc_get_vq(void)
{
	return get_motor_now()->m_motor_state.vq;
}

float mcpwm_foc_get_mod_alpha_raw(void)
{
	return get_motor_now()->m_motor_state.mod_alpha_raw;
}

float mcpwm_foc_get_mod_beta_raw(void)
{
	return get_motor_now()->m_motor_state.mod_beta_raw;
}

float mcpwm_foc_get_mod_alpha_measured(void)
{
	return get_motor_now()->m_motor_state.mod_alpha_measured;
}

float mcpwm_foc_get_mod_beta_measured(void)
{
	return get_motor_now()->m_motor_state.mod_beta_measured;
}

float mcpwm_foc_get_v_alpha(void)
{
	return get_motor_now()->m_motor_state.v_alpha;
}

float mcpwm_foc_get_v_beta(void)
{
	return get_motor_now()->m_motor_state.v_beta;
}

float mcpwm_foc_get_est_lambda(void)
{
	return get_motor_now()->m_observer_state.lambda_est;
}

float mcpwm_foc_get_est_res(void)
{
	return get_motor_now()->m_res_est;
}

// NOTE: Requires the regular HFI sensor mode to run
float mcpwm_foc_get_est_ind(void)
{
	float real_bin0, imag_bin0;
	float real_bin2, imag_bin2;
	get_motor_now()->m_hfi.fft_bin0_func((float *)get_motor_now()->m_hfi.buffer, &real_bin0, &imag_bin0); // real_bin0 contains the average of the inverse of the inductance
	get_motor_now()->m_hfi.fft_bin0_func((float *)get_motor_now()->m_hfi.buffer, &real_bin2, &imag_bin2); // real_bin2 (cosine) and imag_bin2 (sine) contain the magnitude of the measured 2nd harmonic. Note: dual sided and length normalized FFT, so signal magnitude is twice the bin value.
	float offset = real_bin0;
	float amplitude = NORM2_f(real_bin2, imag_bin2) * 2.0;
	float Ld_est = 1.0 / (offset + amplitude);
	float Lq_est = 1.0 / (offset - amplitude);
	return (Ld_est + Lq_est) / 2.0;
}

volatile const hfi_state_t *mcpwm_foc_get_hfi_state(void)
{
	return &get_motor_now()->m_hfi;
}

/**
 * Measure encoder offset and direction.
 *
 * @param current
 * The locking open loop current for the motor.
 *
 * @param print
 * Controls logging during the detection procedure. Set to true to enable
 * logging.
 *
 * @param offset
 * The detected offset.
 *
 * @param ratio
 * The ratio between electrical and mechanical revolutions
 *
 * @param direction
 * The detected direction.
 *
 * @param inverted
 * Is set to true if the encoder reports an increase in angle in the opposite
 * direction of the motor.
 *
 * @return
 * The fault code
 */
int mcpwm_foc_encoder_detect(float current, bool print, float *offset, float *ratio, bool *inverted)
{
	int fault = FAULT_CODE_NONE;
	mc_interface_lock();
	mcpwm_foc_measure_detect_on();

	volatile motor_all_state_t *motor = get_motor_now();

	motor->m_phase_override = true;
	motor->m_id_set = current;
	motor->m_iq_set = 0.0;
	motor->m_control_mode = CONTROL_MODE_CURRENT;
	motor->m_motor_released = false;
	motor->m_state = MC_STATE_RUNNING;

	// Disable timeout
	systime_t tout = timeout_get_timeout_msec();
	float tout_c = timeout_get_brake_current();
	KILL_SW_MODE tout_ksw = timeout_get_kill_sw_mode();
	timeout_reset();
	timeout_configure(60000, 0.0, KILL_SW_MODE_DISABLED);

	// Save configuration
	float offset_old = motor->m_conf->foc_encoder_offset;
	float inverted_old = motor->m_conf->foc_encoder_inverted;
	float ratio_old = motor->m_conf->foc_encoder_ratio;
	float ldiff_old = motor->m_conf->foc_motor_ld_lq_diff;

	motor->m_conf->foc_encoder_offset = 0.0;
	motor->m_conf->foc_encoder_inverted = false;
	motor->m_conf->foc_encoder_ratio = 1.0;
	motor->m_conf->foc_motor_ld_lq_diff = 0.0;

	// Find index
	int cnt = 0;
	while (!encoder_index_found())
	{
		for (float i = 0.0; i < 2.0 * M_PI; i += (2.0 * M_PI) / 500.0)
		{
			motor->m_phase_now_override = i;
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE)
			{
				goto exit_encoder_detect;
			}
			chThdSleepMilliseconds(1);
		}

		cnt++;
		if (cnt > 30)
		{
			// Give up
			break;
		}
	}

	if (print)
	{
		commands_printf("Index found");
	}

	// Rotate
	for (float i = 0.0; i < 2.0 * M_PI; i += (2.0 * M_PI) / 500.0)
	{
		motor->m_phase_now_override = i;
		fault = mc_interface_get_fault();
		if (fault != FAULT_CODE_NONE)
		{
			goto exit_encoder_detect;
		}
		chThdSleepMilliseconds(1);
	}

	if (print)
	{
		commands_printf("Rotated for sync");
	}

	// Inverted and ratio
	chThdSleepMilliseconds(1000);

	const int it_rat = 30;
	float s_sum = 0.0;
	float c_sum = 0.0;
	float first = motor->m_phase_now_encoder;

	for (int i = 0; i < it_rat; i++)
	{
		float phase_old = motor->m_phase_now_encoder;
		float phase_ovr_tmp = motor->m_phase_now_override;
		for (float j = phase_ovr_tmp; j < phase_ovr_tmp + (2.0 / 3.0) * M_PI;
			 j += (2.0 * M_PI) / 500.0)
		{
			motor->m_phase_now_override = j;
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE)
			{
				goto exit_encoder_detect;
			}
			chThdSleepMilliseconds(1);
		}

		utils_norm_angle_rad((float *)&motor->m_phase_now_override);
		chThdSleepMilliseconds(300);
		timeout_reset();
		float diff = utils_angle_difference_rad(motor->m_phase_now_encoder, phase_old);

		float s, c;
		sincosf(diff, &s, &c);
		s_sum += s;
		c_sum += c;

		if (print)
		{
			commands_printf("Diff: %.2f", (double)RAD2DEG_f(diff));
		}

		if (i > 3 && fabsf(utils_angle_difference_rad(motor->m_phase_now_encoder, first)) < fabsf(diff / 2.0))
		{
			break;
		}
	}

	first = motor->m_phase_now_encoder;

	for (int i = 0; i < it_rat; i++)
	{
		float phase_old = motor->m_phase_now_encoder;
		float phase_ovr_tmp = motor->m_phase_now_override;
		for (float j = phase_ovr_tmp; j > phase_ovr_tmp - (2.0 / 3.0) * M_PI; j -= (2.0 * M_PI) / 500.0)
		{
			motor->m_phase_now_override = j;
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE)
			{
				goto exit_encoder_detect;
			}
			chThdSleepMilliseconds(1);
		}
		utils_norm_angle_rad((float *)&motor->m_phase_now_override);
		chThdSleepMilliseconds(300);
		timeout_reset();
		float diff = utils_angle_difference_rad(phase_old, motor->m_phase_now_encoder);

		float s, c;
		sincosf(diff, &s, &c);
		s_sum += s;
		c_sum += c;

		if (print)
		{
			commands_printf("Diff: %.2f", (double)RAD2DEG_f(diff));
		}

		if (i > 3 && fabsf(utils_angle_difference_rad(motor->m_phase_now_encoder, first)) < fabsf(diff / 2.0))
		{
			break;
		}
	}

	float diff = RAD2DEG_f(atan2f(s_sum, c_sum));
	*inverted = diff < 0.0;
	*ratio = roundf(((2.0 / 3.0) * 180.0) / fabsf(diff));

	motor->m_conf->foc_encoder_inverted = *inverted;
	motor->m_conf->foc_encoder_ratio = *ratio;

	if (print)
	{
		commands_printf("Inversion and ratio detected");
		commands_printf("Ratio: %.2f", (double)*ratio);
	}

	// Rotate
	for (float i = motor->m_phase_now_override; i < 2.0 * M_PI; i += (2.0 * M_PI) / 500.0)
	{
		motor->m_phase_now_override = i;
		fault = mc_interface_get_fault();
		if (fault != FAULT_CODE_NONE)
		{
			goto exit_encoder_detect;
		}
		chThdSleepMilliseconds(2);
	}

	if (print)
	{
		commands_printf("Rotated for sync");
		commands_printf("Enc: %.2f", (double)encoder_read_deg());
	}

	const int it_ofs = motor->m_conf->foc_encoder_ratio * 3.0;
	s_sum = 0.0;
	c_sum = 0.0;

	for (int i = 0; i < it_ofs; i++)
	{
		float step = (2.0 * M_PI * motor->m_conf->foc_encoder_ratio) / ((float)it_ofs);
		float override = (float)i * step;

		while (motor->m_phase_now_override != override)
		{
			utils_step_towards((float *)&motor->m_phase_now_override, override, step / 100.0);
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE)
			{
				goto exit_encoder_detect;
			}
			chThdSleepMilliseconds(4);
		}

		chThdSleepMilliseconds(100);
		timeout_reset();

		float angle_diff = utils_angle_difference_rad(motor->m_phase_now_encoder, motor->m_phase_now_override);
		float s, c;
		sincosf(angle_diff, &s, &c);
		s_sum += s;
		c_sum += c;

		if (print)
		{
			commands_printf("Ovr: %.2f/%.2f Diff: %.2f", (double) override, (double)(it_ofs * step), (double)RAD2DEG_f(angle_diff));
		}
	}

	for (int i = it_ofs; i > 0; i--)
	{
		float step = (2.0 * M_PI * motor->m_conf->foc_encoder_ratio) / ((float)it_ofs);
		float override = (float)i * step;

		while (motor->m_phase_now_override != override)
		{
			utils_step_towards((float *)&motor->m_phase_now_override, override, step / 100.0);
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE)
			{
				goto exit_encoder_detect;
			}
			chThdSleepMilliseconds(4);
		}

		chThdSleepMilliseconds(100);
		timeout_reset();

		float angle_diff = utils_angle_difference_rad(motor->m_phase_now_encoder, motor->m_phase_now_override);
		float s, c;
		sincosf(angle_diff, &s, &c);
		s_sum += s;
		c_sum += c;

		if (print)
		{
			commands_printf("Ovr: %.2f/%.2f Diff: %.2f", (double) override, (double)(it_ofs * step), (double)RAD2DEG_f(angle_diff));
		}
	}

	*offset = RAD2DEG_f(atan2f(s_sum, c_sum));

	if (print)
	{
		commands_printf("Avg: %.2f", (double)*offset);
	}

	utils_norm_angle(offset);

	if (print)
	{
		commands_printf("Offset detected");
	}

exit_encoder_detect:
	motor->m_id_set = 0.0;
	motor->m_iq_set = 0.0;
	motor->m_phase_override = false;
	motor->m_control_mode = CONTROL_MODE_NONE;
	motor->m_state = MC_STATE_OFF;
	stop_pwm_hw((motor_all_state_t *)motor);

	// Restore configuration
	motor->m_conf->foc_encoder_inverted = inverted_old;
	motor->m_conf->foc_encoder_offset = offset_old;
	motor->m_conf->foc_encoder_ratio = ratio_old;
	motor->m_conf->foc_motor_ld_lq_diff = ldiff_old;

	// Enable timeout
	timeout_configure(tout, tout_c, tout_ksw);

	mcpwm_foc_measure_detect_off();
	mc_interface_unlock();
	return fault;
}

/**
 * Lock the motor with a current and sample the voltage and current to
 * calculate the motor resistance.
 *
 * @param current
 * The locking current.
 *
 * @param samples
 * The number of samples to take.
 *
 * @param stop_after
 * Stop motor after finishing the measurement. Otherwise, the current will
 * still be applied after returning. Setting this to false is useful if you want
 * to run this function again right away, without stopping the motor in between.
 *
 * @param resistance
 * The calculated motor resistance
 *
 * @return
 * The fault code.
 */
int mcpwm_foc_measure_resistance(float current, int samples, bool stop_after, float *resistance)
{
	mc_interface_lock();
	mcpwm_foc_measure_detect_on();

	volatile motor_all_state_t *motor = get_motor_now();
	int fault = FAULT_CODE_NONE;

	motor->m_phase_override = true;
	motor->m_phase_now_override = 0.0;
	motor->m_id_set = 0.0;
	motor->m_control_mode = CONTROL_MODE_CURRENT;
	motor->m_motor_released = false;
	motor->m_state = MC_STATE_RUNNING;

	// Disable timeout
	systime_t tout = timeout_get_timeout_msec();
	float tout_c = timeout_get_brake_current();
	KILL_SW_MODE tout_ksw = timeout_get_kill_sw_mode();
	timeout_reset();
	timeout_configure(60000, 0.0, KILL_SW_MODE_DISABLED);

	// Ramp up the current slowly
	while (fabsf(motor->m_iq_set - current) > 0.001)
	{
		utils_step_towards((float *)&motor->m_iq_set, current, fabsf(current) / 200.0);
		fault = mc_interface_get_fault();
		if (fault != FAULT_CODE_NONE)
		{
			motor->m_id_set = 0.0;
			motor->m_iq_set = 0.0;
			motor->m_phase_override = false;
			motor->m_control_mode = CONTROL_MODE_NONE;
			motor->m_state = MC_STATE_OFF;
			stop_pwm_hw((motor_all_state_t *)motor);

			timeout_configure(tout, tout_c, tout_ksw);
			mcpwm_foc_measure_detect_off();
			mc_interface_unlock();

			return fault;
		}
		chThdSleepMilliseconds(1);
	}

	// Wait for the current to rise and the motor to lock.
	chThdSleepMilliseconds(50);

	// Sample
	motor->m_samples.avg_current_tot = 0.0;
	motor->m_samples.avg_voltage_tot = 0.0;
	motor->m_samples.sample_num = 0;

	int cnt = 0;
	while (motor->m_samples.sample_num < samples)
	{
		chThdSleepMilliseconds(1);
		cnt++;
		// Timeout
		if (cnt > 10000)
		{
			break;
		}
		fault = mc_interface_get_fault();
		if (fault != FAULT_CODE_NONE)
		{
			motor->m_id_set = 0.0;
			motor->m_iq_set = 0.0;
			motor->m_phase_override = false;
			motor->m_control_mode = CONTROL_MODE_NONE;
			motor->m_state = MC_STATE_OFF;
			stop_pwm_hw((motor_all_state_t *)motor);

			timeout_configure(tout, tout_c, tout_ksw);
			mcpwm_foc_measure_detect_off();
			mc_interface_unlock();

			return fault;
		}
	}

	const float current_avg = motor->m_samples.avg_current_tot / (float)motor->m_samples.sample_num;
	const float voltage_avg = motor->m_samples.avg_voltage_tot / (float)motor->m_samples.sample_num;

	// Stop
	if (stop_after)
	{
		motor->m_id_set = 0.0;
		motor->m_iq_set = 0.0;
		motor->m_phase_override = false;
		motor->m_control_mode = CONTROL_MODE_NONE;
		motor->m_state = MC_STATE_OFF;
		stop_pwm_hw((motor_all_state_t *)motor);
	}

	// Enable timeout
	timeout_configure(tout, tout_c, tout_ksw);
	mcpwm_foc_measure_detect_off();
	mc_interface_unlock();

	*resistance = voltage_avg / current_avg;

	return fault;
}

/**
 * Measure the motor inductance with short voltage pulses.
 *
 * @param duty
 * The duty cycle to use in the pulses.
 *
 * @param samples
 * The number of samples to average over.
 *
 * @param
 * The current that was used for this measurement.
 *
 * @inductance
 * The average d and q axis inductance in uH.
 *
 * @return
 * The fault code
 */
int mcpwm_foc_measure_inductance(float duty, int samples, float *curr, float *ld_lq_diff, float *inductance)
{
	volatile motor_all_state_t *motor = get_motor_now();
	int fault = FAULT_CODE_NONE;

	mc_foc_sensor_mode sensor_mode_old = motor->m_conf->foc_sensor_mode;
	mc_foc_hfi_amb_mode amb_mode_old = motor->m_conf->foc_hfi_amb_mode;
	float f_zv_old = motor->m_conf->foc_f_zv;
	float hfi_voltage_start_old = motor->m_conf->foc_hfi_voltage_start;
	float hfi_voltage_run_old = motor->m_conf->foc_hfi_voltage_run;
	float hfi_voltage_max_old = motor->m_conf->foc_hfi_voltage_max;
	float sl_erpm_hfi_old = motor->m_conf->foc_sl_erpm_hfi;
	mc_foc_control_sample_mode foc_control_sample_mode_old = motor->m_conf->foc_control_sample_mode;
	foc_hfi_samples samples_old = motor->m_conf->foc_hfi_samples;
	mc_foc_current_sample_mode foc_current_sample_mode_old = motor->m_conf->foc_current_sample_mode;

	mc_interface_lock();
	mcpwm_foc_measure_detect_on();
	motor->m_control_mode = CONTROL_MODE_NONE;
	motor->m_state = MC_STATE_OFF;
	stop_pwm_hw((motor_all_state_t *)motor);

	motor->m_conf->foc_sensor_mode = FOC_SENSOR_MODE_HFI;
	motor->m_conf->foc_hfi_amb_mode = FOC_AMB_MODE_SIX_VECTOR;
	motor->m_conf->foc_hfi_voltage_start = duty * mc_interface_get_input_voltage_filtered() * (2.0 / 3.0) * SQRT3_BY_2;
	motor->m_conf->foc_hfi_voltage_run = duty * mc_interface_get_input_voltage_filtered() * (2.0 / 3.0) * SQRT3_BY_2;
	motor->m_conf->foc_hfi_voltage_max = duty * mc_interface_get_input_voltage_filtered() * (2.0 / 3.0) * SQRT3_BY_2;
	motor->m_conf->foc_sl_erpm_hfi = 20000.0;
	motor->m_conf->foc_control_sample_mode = FOC_CONTROL_SAMPLE_MODE_V0;
	motor->m_conf->foc_hfi_samples = HFI_SAMPLES_32;
	motor->m_conf->foc_current_sample_mode = FOC_CURRENT_SAMPLE_MODE_LONGEST_ZERO;

	if (motor->m_conf->foc_f_zv > 30.0e3)
	{
		motor->m_conf->foc_f_zv = 30.0e3;
	}

	mcpwm_foc_set_configuration(motor->m_conf);

	chThdSleepMilliseconds(1);

	timeout_reset();
	mcpwm_foc_set_duty(0.0);
	chThdSleepMilliseconds(1);

	int ready_cnt = 0;
	while (!motor->m_hfi.ready)
	{
		chThdSleepMilliseconds(1);
		ready_cnt++;
		if (ready_cnt > 100)
		{
			break;
		}
	}

	if (samples < 10)
	{
		samples = 10;
	}

	float l_sum = 0.0;
	float ld_lq_diff_sum = 0.0;
	float i_sum = 0.0;
	float iterations = 0.0;

	for (int i = 0; i < (samples / 10); i++)
	{
		timeout_reset();
		mcpwm_foc_set_duty(0.0);

		fault = mc_interface_get_fault();
		if (fault != FAULT_CODE_NONE)
		{
			motor->m_id_set = 0.0;
			motor->m_iq_set = 0.0;
			motor->m_control_mode = CONTROL_MODE_NONE;
			motor->m_state = MC_STATE_OFF;
			stop_pwm_hw((motor_all_state_t *)motor);

			motor->m_conf->foc_sensor_mode = sensor_mode_old;
			motor->m_conf->foc_hfi_amb_mode = amb_mode_old;
			motor->m_conf->foc_f_zv = f_zv_old;
			motor->m_conf->foc_hfi_voltage_start = hfi_voltage_start_old;
			motor->m_conf->foc_hfi_voltage_run = hfi_voltage_run_old;
			motor->m_conf->foc_hfi_voltage_max = hfi_voltage_max_old;
			motor->m_conf->foc_sl_erpm_hfi = sl_erpm_hfi_old;
			motor->m_conf->foc_control_sample_mode = foc_control_sample_mode_old;
			motor->m_conf->foc_hfi_samples = samples_old;
			motor->m_conf->foc_current_sample_mode = foc_current_sample_mode_old;

			mcpwm_foc_set_configuration(motor->m_conf);
			mcpwm_foc_measure_detect_off();
			mc_interface_unlock();

			return fault;
		}

		chThdSleepMilliseconds(10);

		float real_bin0, imag_bin0;
		float real_bin2, imag_bin2;
		float real_bin0_i, imag_bin0_i;

		motor->m_hfi.fft_bin0_func((float *)motor->m_hfi.buffer, &real_bin0, &imag_bin0);			  // real_bin0 contains the average of the inverse of the inductance
		motor->m_hfi.fft_bin2_func((float *)motor->m_hfi.buffer, &real_bin2, &imag_bin2);			  // real_bin2 (cosine) and imag_bin2 (sine) contain the magnitude of the measured 2nd harmonic. Note: dual sided and length normalized FFT, so signal magnitude is twice the bin value.
		motor->m_hfi.fft_bin0_func((float *)motor->m_hfi.buffer_current, &real_bin0_i, &imag_bin0_i); // real_bin0_i contains the average delta current

		// l_sum += real_bin0;
		// i_sum += real_bin0_i;

		// See https://vesc-project.com/comment/8338#comment-8338
		// ld_lq_diff_sum += 4.0 * NORM2_f(real_bin2, imag_bin2);

		// Above was an approximation that is only valid for motors with not too much LdLq difference. Below is correct (assuming Ld < Lq).
		float offset = real_bin0;
		float amplitude = NORM2_f(real_bin2, imag_bin2) * 2.0;
		float Ld_est = 1.0 / (offset + amplitude);
		float Lq_est = 1.0 / (offset - amplitude);

		l_sum += (Ld_est + Lq_est) / 2.0;
		ld_lq_diff_sum += (Lq_est - Ld_est);

		i_sum += real_bin0_i;

		iterations++;
	}

	mcpwm_foc_set_current(0.0);

	motor->m_conf->foc_sensor_mode = sensor_mode_old;
	motor->m_conf->foc_hfi_amb_mode = amb_mode_old;
	motor->m_conf->foc_f_zv = f_zv_old;
	motor->m_conf->foc_hfi_voltage_start = hfi_voltage_start_old;
	motor->m_conf->foc_hfi_voltage_run = hfi_voltage_run_old;
	motor->m_conf->foc_hfi_voltage_max = hfi_voltage_max_old;
	motor->m_conf->foc_sl_erpm_hfi = sl_erpm_hfi_old;
	motor->m_conf->foc_control_sample_mode = foc_control_sample_mode_old;
	motor->m_conf->foc_hfi_samples = samples_old;
	motor->m_conf->foc_current_sample_mode = foc_current_sample_mode_old;

	mcpwm_foc_set_configuration(motor->m_conf);

	mcpwm_foc_measure_detect_off();
	mc_interface_unlock();

	// The observer is more stable when the inductance is underestimated compared to overestimated,
	// so scale it by 0.8. This helps motors that start to saturate at higher currents and when
	// the hardware has problems measuring the inductance correctly. Another reason for decreasing the
	// measured value is that delays in the hardware and/or a high resistance compared to inductance
	// will cause the value to be overestimated.
	// NOTE: This used to be 0.8, but was changed to 0.9 as that works better with HFIv2 on most motors.
	float ind_scale_factor = 0.9;

	if (curr)
	{
		*curr = i_sum / iterations;
	}

	if (ld_lq_diff)
	{
		*ld_lq_diff = (ld_lq_diff_sum / iterations) * 1e6 * ind_scale_factor;
	}

	*inductance = (l_sum / iterations) * 1e6 * ind_scale_factor;
	return fault;
}

/**
 * Measure the motor inductance with short voltage pulses. The difference from the
 * other function is that this one will aim for a specific measurement current. It
 * will also use an appropriate switching frequency.
 *
 * @param curr_goal
 * The measurement current to aim for.
 *
 * @param samples
 * The number of samples to average over.
 *
 * @param *curr
 * The current that was used for this measurement.
 *
 * @inductance
 * The average d and q axis inductance in uH.
 *
 * @return
 * The fault code
 */
int mcpwm_foc_measure_inductance_current(float curr_goal, int samples, float *curr, float *ld_lq_diff, float *inductance)
{
	int fault = FAULT_CODE_NONE;
	float duty_last = 0.0;
	for (float i = 0.02; i < 0.5; i *= 1.5)
	{
		utils_truncate_number_abs(&i, 0.6);
		float i_tmp;
		fault = mcpwm_foc_measure_inductance(i, 10, &i_tmp, 0, 0);
		if (fault != FAULT_CODE_NONE)
		{
			return fault;
		}

		duty_last = i;
		if (i_tmp >= curr_goal)
		{
			break;
		}
	}
	fault = mcpwm_foc_measure_inductance(duty_last, samples, curr, ld_lq_diff, inductance);
	return fault;
}

bool mcpwm_foc_beep(float freq, float time, float voltage)
{
	if (mc_interface_get_fault() != FAULT_CODE_NONE)
	{
		return false;
	}

	volatile motor_all_state_t *motor = get_motor_now();

	mc_foc_sensor_mode sensor_mode_old = motor->m_conf->foc_sensor_mode;
	mc_foc_hfi_amb_mode amb_mode_old = motor->m_conf->foc_hfi_amb_mode;
	float f_zv_old = motor->m_conf->foc_f_zv;
	float hfi_voltage_start_old = motor->m_conf->foc_hfi_voltage_start;
	float hfi_voltage_run_old = motor->m_conf->foc_hfi_voltage_run;
	float hfi_voltage_max_old = motor->m_conf->foc_hfi_voltage_max;
	float sl_erpm_hfi_old = motor->m_conf->foc_sl_erpm_hfi;
	mc_foc_control_sample_mode foc_control_sample_mode_old = motor->m_conf->foc_control_sample_mode;
	foc_hfi_samples samples_old = motor->m_conf->foc_hfi_samples;
	uint16_t start_samples_old = motor->m_conf->foc_hfi_start_samples;

	mc_interface_lock();
	motor->m_control_mode = CONTROL_MODE_NONE;
	motor->m_state = MC_STATE_OFF;
	stop_pwm_hw((motor_all_state_t *)motor);

	motor->m_conf->foc_sensor_mode = FOC_SENSOR_MODE_HFI;
	motor->m_conf->foc_hfi_amb_mode = FOC_AMB_MODE_SIX_VECTOR;
	motor->m_conf->foc_hfi_voltage_start = voltage;
	motor->m_conf->foc_hfi_voltage_run = voltage;
	motor->m_conf->foc_hfi_voltage_max = voltage;
	motor->m_conf->foc_sl_erpm_hfi = 20000.0;
	motor->m_conf->foc_control_sample_mode = FOC_CONTROL_SAMPLE_MODE_V0;
	motor->m_conf->foc_hfi_samples = HFI_SAMPLES_8;
	motor->m_conf->foc_hfi_start_samples = 10;

	freq *= 4.0;

	if (freq > 3500)
	{
		motor->m_conf->foc_sensor_mode = FOC_SENSOR_MODE_HFI_V3;
		freq /= 8.0;
	}

	motor->m_conf->foc_f_zv = freq * 8.0;

	utils_truncate_number(&motor->m_conf->foc_f_zv, 3.0e3, 30.0e3);

	mcpwm_foc_set_configuration(motor->m_conf);

	chThdSleepMilliseconds(1);

	timeout_reset();
	mcpwm_foc_set_duty(0.0);

	int ms_sleep = (time * 1000.0) - 1;
	if (ms_sleep > 0)
	{
		chThdSleepMilliseconds(ms_sleep);
	}

	mcpwm_foc_set_current(0.0);

	motor->m_conf->foc_sensor_mode = sensor_mode_old;
	motor->m_conf->foc_hfi_amb_mode = amb_mode_old;
	motor->m_conf->foc_f_zv = f_zv_old;
	motor->m_conf->foc_hfi_voltage_start = hfi_voltage_start_old;
	motor->m_conf->foc_hfi_voltage_run = hfi_voltage_run_old;
	motor->m_conf->foc_hfi_voltage_max = hfi_voltage_max_old;
	motor->m_conf->foc_sl_erpm_hfi = sl_erpm_hfi_old;
	motor->m_conf->foc_control_sample_mode = foc_control_sample_mode_old;
	motor->m_conf->foc_hfi_samples = samples_old;
	motor->m_conf->foc_hfi_start_samples = start_samples_old;

	mcpwm_foc_set_configuration(motor->m_conf);

	mc_interface_unlock();

	return true;
}

bool mcpwm_foc_play_tone(int channel, float freq, float voltage)
{
	if (mc_interface_get_fault() != FAULT_CODE_NONE)
	{
		return false;
	}

	if (channel < 0 || channel >= MC_AUDIO_CHANNELS)
	{
		return false;
	}

	volatile motor_all_state_t *motor = get_motor_now();

	if (freq <= 0.1 || freq > motor->m_conf->foc_f_zv * 0.5)
	{
		return false;
	}

	motor->m_audio.table_freq[channel] = freq;
	motor->m_audio.table_voltage[channel] = voltage;
	motor->m_audio.mode = MC_AUDIO_TABLE;

	if (voltage < 0.01)
	{
		return true;
	}

	mcpwm_foc_set_current_off_delay(1.0);

	if (motor->m_state != MC_STATE_RUNNING)
	{
		motor->m_control_mode = CONTROL_MODE_CURRENT;
		motor->m_iq_set = 0.0;
		motor->m_id_set = 0.0;
		motor->m_motor_released = false;
		motor->m_state = MC_STATE_RUNNING;
	}

	return true;
}

void mcpwm_foc_stop_audio(bool reset)
{
	volatile mc_audio_state *audio = &get_motor_now()->m_audio;
	audio->mode = MC_AUDIO_OFF;

	if (reset)
	{
		init_audio_state(audio);
	}
}

bool mcpwm_foc_set_audio_sample_table(int channel, const float *samples, int len)
{
	if (channel < 0 || channel >= MC_AUDIO_CHANNELS)
	{
		return false;
	}

	volatile mc_audio_state *audio = &get_motor_now()->m_audio;

	audio->table[channel] = samples;
	audio->table_len[channel] = len;
	audio->table_pos[channel] = 0.0;

	return true;
}

const float *mcpwm_foc_get_audio_sample_table(int channel)
{
	if (channel < 0 || channel >= MC_AUDIO_CHANNELS)
	{
		return false;
	}

	volatile mc_audio_state *audio = &get_motor_now()->m_audio;

	return audio->table[channel];
}

bool mcpwm_foc_play_audio_samples(const int8_t *samples, int num_samp, float f_samp, float voltage)
{
	if (mc_interface_get_fault() != FAULT_CODE_NONE)
	{
		return false;
	}

	volatile motor_all_state_t *motor = get_motor_now();
	volatile mc_audio_state *audio = &motor->m_audio;

	audio->sample_freq = f_samp;
	audio->sample_voltage = voltage;
	motor->m_audio.mode = MC_AUDIO_SAMPLED;

	bool res = false;

	if (samples)
	{
		if (!audio->sample_table_filled[0])
		{
			audio->sample_table[0] = samples;
			audio->sample_table_len[0] = num_samp;
			audio->sample_table_filled[0] = true;
			res = true;
		}
		else if (!audio->sample_table_filled[1])
		{
			audio->sample_table[1] = samples;
			audio->sample_table_len[1] = num_samp;
			audio->sample_table_filled[1] = true;
			res = true;
		}
	}

	mcpwm_foc_set_current_off_delay(1.0);

	if (motor->m_state != MC_STATE_RUNNING)
	{
		motor->m_control_mode = CONTROL_MODE_CURRENT;
		motor->m_iq_set = 0.0;
		motor->m_id_set = 0.0;
		motor->m_motor_released = false;
		motor->m_state = MC_STATE_RUNNING;
	}

	return res;
}

/**
 * Automatically measure the resistance and inductance of the motor with small steps.
 *
 * @param res
 * The measured resistance in ohm.
 *
 * @param ind
 * The measured inductance in microhenry.
 *
 * @param ld_lq_diff
 * The measured difference in D axis and Q axis inductance.
 *
 * @return
 * The fault code
 */
int mcpwm_foc_measure_res_ind(float *res, float *ind, float *ld_lq_diff)
{
	volatile motor_all_state_t *motor = get_motor_now();
	int fault = FAULT_CODE_NONE;

	const float kp_old = motor->m_conf->foc_current_kp;
	const float ki_old = motor->m_conf->foc_current_ki;
	const float res_old = motor->m_conf->foc_motor_r;

	motor->m_conf->foc_current_kp = 0.001;
	motor->m_conf->foc_current_ki = 1.0;

	float i_last = 0.0;
	for (float i = 2.0; i < (motor->m_conf->l_current_max / 2.0); i *= 1.5)
	{
		float r_tmp = 0.0;
		fault = mcpwm_foc_measure_resistance(i, 20, false, &r_tmp);
		if (fault != FAULT_CODE_NONE || r_tmp == 0.0)
		{
			goto exit_measure_res_ind;
		}
		if (i > (1.0 / r_tmp))
		{
			i_last = i;
			break;
		}
	}

	if (i_last < 0.01)
	{
		i_last = (motor->m_conf->l_current_max / 2.0);
	}

#ifdef HW_AXIOM_FORCE_HIGH_CURRENT_MEASUREMENTS
	i_last = (motor->m_conf->l_current_max / 2.0);
#endif

	fault = mcpwm_foc_measure_resistance(i_last, 200, true, res);
	if (fault == FAULT_CODE_NONE && *res != 0.0)
	{
		motor->m_conf->foc_motor_r = *res;
		mcpwm_foc_set_current(0.0);
		chThdSleepMilliseconds(10);
		fault = mcpwm_foc_measure_inductance_current(i_last, 200, 0, ld_lq_diff, ind);
	}

exit_measure_res_ind:
	motor->m_conf->foc_current_kp = kp_old;
	motor->m_conf->foc_current_ki = ki_old;
	motor->m_conf->foc_motor_r = res_old;
	return fault;
}

/**
 * Run the motor in open loop and figure out at which angles the hall sensors are.
 *
 * @param current
 * Current to use.
 *
 * @param hall_table
 * Table to store the result to.
 *
 * @result
 * true: Success
 * false: Something went wrong
 *
 * @return
 * The fault code
 */
int mcpwm_foc_hall_detect(float current, uint8_t *hall_table, bool *result)
{
	volatile motor_all_state_t *motor = get_motor_now();
	int fault = FAULT_CODE_NONE;
	mc_interface_lock();
	mcpwm_foc_measure_detect_on();

	motor->m_phase_override = true;
	motor->m_id_set = 0.0;
	motor->m_iq_set = 0.0;
	motor->m_control_mode = CONTROL_MODE_CURRENT;
	motor->m_motor_released = false;
	motor->m_state = MC_STATE_RUNNING;

	// MTPA overrides id target
	MTPA_MODE mtpa_old = motor->m_conf->foc_mtpa_mode;
	motor->m_conf->foc_mtpa_mode = MTPA_MODE_OFF;

	// Disable timeout
	systime_t tout = timeout_get_timeout_msec();
	float tout_c = timeout_get_brake_current();
	KILL_SW_MODE tout_ksw = timeout_get_kill_sw_mode();
	timeout_reset();
	timeout_configure(60000, 0.0, KILL_SW_MODE_DISABLED);

	// Lock the motor
	motor->m_phase_now_override = 0;

	*result = false;

	for (int i = 0; i < 1000; i++)
	{
		motor->m_id_set = (float)i * current / 1000.0;
		fault = mc_interface_get_fault();
		if (fault != FAULT_CODE_NONE)
		{
			goto exit_hall_detect;
		}
		chThdSleepMilliseconds(1);
	}

	float sin_hall[8];
	float cos_hall[8];
	int hall_iterations[8];
	memset(sin_hall, 0, sizeof(sin_hall));
	memset(cos_hall, 0, sizeof(cos_hall));
	memset(hall_iterations, 0, sizeof(hall_iterations));

	// Forwards
	for (int i = 0; i < 3; i++)
	{
		for (int j = 0; j < 360; j++)
		{
			motor->m_phase_now_override = DEG2RAD_f(j);
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE)
			{
				goto exit_hall_detect;
			}
			chThdSleepMilliseconds(5);

			int hall = utils_read_hall(motor != &m_motor_1, motor->m_conf->m_hall_extra_samples);
			float s, c;
			sincosf(motor->m_phase_now_override, &s, &c);
			sin_hall[hall] += s;
			cos_hall[hall] += c;
			hall_iterations[hall]++;
		}
	}

	// Reverse
	for (int i = 0; i < 3; i++)
	{
		for (int j = 360; j >= 0; j--)
		{
			motor->m_phase_now_override = DEG2RAD_f(j);
			fault = mc_interface_get_fault();
			if (fault != FAULT_CODE_NONE)
			{
				goto exit_hall_detect;
			}
			chThdSleepMilliseconds(5);

			int hall = utils_read_hall(motor != &m_motor_1, motor->m_conf->m_hall_extra_samples);
			float s, c;
			sincosf(motor->m_phase_now_override, &s, &c);
			sin_hall[hall] += s;
			cos_hall[hall] += c;
			hall_iterations[hall]++;
		}
	}

	int fails = 0;
	for (int i = 0; i < 8; i++)
	{
		if (hall_iterations[i] > 30)
		{
			float ang = RAD2DEG_f(atan2f(sin_hall[i], cos_hall[i]));
			utils_norm_angle(&ang);
			hall_table[i] = (uint8_t)(ang * 200.0 / 360.0);
		}
		else
		{
			hall_table[i] = 255;
			fails++;
		}
	}
	*result = (fails == 2);

exit_hall_detect:
	motor->m_id_set = 0.0;
	motor->m_iq_set = 0.0;
	motor->m_phase_override = false;
	motor->m_control_mode = CONTROL_MODE_NONE;
	motor->m_state = MC_STATE_OFF;
	stop_pwm_hw((motor_all_state_t *)motor);
	motor->m_conf->foc_mtpa_mode = mtpa_old;
	timeout_configure(tout, tout_c, tout_ksw);
	mcpwm_foc_measure_detect_off();
	mc_interface_unlock();

	return fault;
}

/**
 * Calibrate voltage and current offsets. For the observer to work at low modulation it
 * is very important to get all current and voltage offsets right. Therefore we store
 * the offsets for when the motor is undriven and when it is driven separately. The
 * motor is driven at 50% modulation on all phases when measuring the driven offset, which
 * corresponds to space-vector modulation with 0 amplitude.
 *
 * cal_undriven:
 * Calibrate undriven voltages too. This requires the motor to stand still.
 *
 * return:
 * -1: Timed out while waiting for fault code to go away.
 * 1: Success
 *
 */
#ifndef HW_USE_ALTERNATIVE_DC_CAL
int mcpwm_foc_dc_cal(bool cal_undriven)
{
	// Wait max 5 seconds for DRV-fault to go away
	int cnt = 0;
	while (IS_DRV_FAULT())
	{
		chThdSleepMilliseconds(1);
		cnt++;
		if (cnt > 5000)
		{
			return -1;
		}
	};

	chThdSleepMilliseconds(1000);

	// Disable timeout
	systime_t tout = timeout_get_timeout_msec();
	float tout_c = timeout_get_brake_current();
	KILL_SW_MODE tout_ksw = timeout_get_kill_sw_mode();
	timeout_reset();
	timeout_configure(60000, 0.0, KILL_SW_MODE_DISABLED);

	// Measure driven offsets
	// NOTE: One phase is measured at a time while the others are left
	// floating so that no torque is generated in case the motor is spinning
	// at boot.

	const float samples = 1000.0;
	float current_sum[3] = {0.0, 0.0, 0.0};
	float voltage_sum[3] = {0.0, 0.0, 0.0};

	TIMER_UPDATE_DUTY_M1(TMR1->pr / 2U, TMR1->pr / 2U, TMR1->pr / 2U);

	// Start PWM on phase 1
	stop_pwm_hw((motor_all_state_t *)&m_motor_1);
	PHASE_FILTER_ON();
	tmr_output_channel_mode_select(TMR1, TMR_SELECT_CHANNEL_1,
								   TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_1C, TRUE);
	tmr_event_sw_trigger(TMR1, TMR_HALL_SWTRIG);

#ifdef HW_HAS_DUAL_MOTORS
	float current_sum_m2[3] = {0.0, 0.0, 0.0};
	float voltage_sum_m2[3] = {0.0, 0.0, 0.0};
	TIMER_UPDATE_DUTY_M2(TIM8->ARR / 2, TIM8->ARR / 2, TIM8->ARR / 2);

	stop_pwm_hw((motor_all_state_t *)&m_motor_2);
	PHASE_FILTER_ON_M2();
	TIM_SelectOCxM(TIM8, TIM_Channel_1, TIM_OCMode_PWM1);
	TIM_CCxCmd(TIM8, TIM_Channel_1, TIM_CCx_Enable);
	TIM_CCxNCmd(TIM8, TIM_Channel_1, TIM_CCxN_Enable);
	TIM_GenerateEvent(TIM8, TIM_EventSource_COM);
#endif

	chThdSleep(1);

	for (float i = 0; i < samples; i++)
	{
		current_sum[0] += m_motor_1.m_currents_adc[0];
		voltage_sum[0] += ADC_V_L1_VOLTS;
#ifdef HW_HAS_DUAL_MOTORS
		current_sum_m2[0] += m_motor_2.m_currents_adc[0];
		voltage_sum_m2[0] += ADC_V_L4_VOLTS;
#endif
		chThdSleep(1);
	}

	// Start PWM on phase 2
	stop_pwm_hw((motor_all_state_t *)&m_motor_1);
	PHASE_FILTER_ON();
	tmr_output_channel_mode_select(TMR1, TMR_SELECT_CHANNEL_2,
								   TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_2C, TRUE);
	tmr_event_sw_trigger(TMR1, TMR_HALL_SWTRIG);

#ifdef HW_HAS_DUAL_MOTORS
	stop_pwm_hw((motor_all_state_t *)&m_motor_2);
	PHASE_FILTER_ON_M2();
	TIM_SelectOCxM(TIM8, TIM_Channel_2, TIM_OCMode_PWM1);
	TIM_CCxCmd(TIM8, TIM_Channel_2, TIM_CCx_Enable);
	TIM_CCxNCmd(TIM8, TIM_Channel_2, TIM_CCxN_Enable);
	TIM_GenerateEvent(TIM8, TIM_EventSource_COM);
#endif

	chThdSleep(1);

	for (float i = 0; i < samples; i++)
	{
		current_sum[1] += m_motor_1.m_currents_adc[1];
		voltage_sum[1] += ADC_V_L2_VOLTS;
#ifdef HW_HAS_DUAL_MOTORS
		current_sum_m2[1] += m_motor_2.m_currents_adc[1];
		voltage_sum_m2[1] += ADC_V_L5_VOLTS;
#endif
		chThdSleep(1);
	}

	// Start PWM on phase 3
	stop_pwm_hw((motor_all_state_t *)&m_motor_1);
	PHASE_FILTER_ON();
	tmr_output_channel_mode_select(TMR1, TMR_SELECT_CHANNEL_3,
								   TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_3C, TRUE);
	tmr_event_sw_trigger(TMR1, TMR_HALL_SWTRIG);

#ifdef HW_HAS_DUAL_MOTORS
	stop_pwm_hw((motor_all_state_t *)&m_motor_2);
	PHASE_FILTER_ON_M2();
	TIM_SelectOCxM(TIM8, TIM_Channel_3, TIM_OCMode_PWM1);
	TIM_CCxCmd(TIM8, TIM_Channel_3, TIM_CCx_Enable);
	TIM_CCxNCmd(TIM8, TIM_Channel_3, TIM_CCxN_Enable);
	TIM_GenerateEvent(TIM8, TIM_EventSource_COM);
#endif

	chThdSleep(1);

	for (float i = 0; i < samples; i++)
	{
		current_sum[2] += m_motor_1.m_currents_adc[2];
		voltage_sum[2] += ADC_V_L3_VOLTS;
#ifdef HW_HAS_DUAL_MOTORS
		current_sum_m2[2] += m_motor_2.m_currents_adc[2];
		voltage_sum_m2[2] += ADC_V_L6_VOLTS;
#endif
		chThdSleep(1);
	}

	stop_pwm_hw((motor_all_state_t *)&m_motor_1);

	m_motor_1.m_conf->foc_offsets_current[0] = current_sum[0] / samples;
	m_motor_1.m_conf->foc_offsets_current[1] = current_sum[1] / samples;
	m_motor_1.m_conf->foc_offsets_current[2] = current_sum[2] / samples;

	voltage_sum[0] /= samples;
	voltage_sum[1] /= samples;
	voltage_sum[2] /= samples;
	float v_avg = (voltage_sum[0] + voltage_sum[1] + voltage_sum[2]) / 3.0;

	m_motor_1.m_conf->foc_offsets_voltage[0] = voltage_sum[0] - v_avg;
	m_motor_1.m_conf->foc_offsets_voltage[1] = voltage_sum[1] - v_avg;
	m_motor_1.m_conf->foc_offsets_voltage[2] = voltage_sum[2] - v_avg;

#ifdef HW_HAS_DUAL_MOTORS
	stop_pwm_hw((motor_all_state_t *)&m_motor_2);

	m_motor_2.m_conf->foc_offsets_current[0] = current_sum_m2[0] / samples;
	m_motor_2.m_conf->foc_offsets_current[1] = current_sum_m2[1] / samples;
	m_motor_2.m_conf->foc_offsets_current[2] = current_sum_m2[2] / samples;

	voltage_sum_m2[0] /= samples;
	voltage_sum_m2[1] /= samples;
	voltage_sum_m2[2] /= samples;
	v_avg = (voltage_sum_m2[0] + voltage_sum_m2[1] + voltage_sum_m2[2]) / 3.0;

	m_motor_2.m_conf->foc_offsets_voltage[0] = voltage_sum_m2[0] - v_avg;
	m_motor_2.m_conf->foc_offsets_voltage[1] = voltage_sum_m2[1] - v_avg;
	m_motor_2.m_conf->foc_offsets_voltage[2] = voltage_sum_m2[2] - v_avg;
#endif

	// Measure undriven offsets

	if (cal_undriven)
	{
		chThdSleepMilliseconds(10);

		voltage_sum[0] = 0.0;
		voltage_sum[1] = 0.0;
		voltage_sum[2] = 0.0;
#ifdef HW_HAS_DUAL_MOTORS
		voltage_sum_m2[0] = 0.0;
		voltage_sum_m2[1] = 0.0;
		voltage_sum_m2[2] = 0.0;
#endif

		for (float i = 0; i < samples; i++)
		{
			v_avg = (ADC_V_L1_VOLTS + ADC_V_L2_VOLTS + ADC_V_L3_VOLTS) / 3.0;
			voltage_sum[0] += ADC_V_L1_VOLTS - v_avg;
			voltage_sum[1] += ADC_V_L2_VOLTS - v_avg;
			voltage_sum[2] += ADC_V_L3_VOLTS - v_avg;
#ifdef HW_HAS_DUAL_MOTORS
			v_avg = (ADC_V_L4_VOLTS + ADC_V_L5_VOLTS + ADC_V_L6_VOLTS) / 3.0;
			voltage_sum_m2[0] += ADC_V_L4_VOLTS - v_avg;
			voltage_sum_m2[1] += ADC_V_L5_VOLTS - v_avg;
			voltage_sum_m2[2] += ADC_V_L6_VOLTS - v_avg;
#endif
			chThdSleep(1);
		}

		stop_pwm_hw((motor_all_state_t *)&m_motor_1);

		voltage_sum[0] /= samples;
		voltage_sum[1] /= samples;
		voltage_sum[2] /= samples;

		m_motor_1.m_conf->foc_offsets_voltage_undriven[0] = voltage_sum[0];
		m_motor_1.m_conf->foc_offsets_voltage_undriven[1] = voltage_sum[1];
		m_motor_1.m_conf->foc_offsets_voltage_undriven[2] = voltage_sum[2];
#ifdef HW_HAS_DUAL_MOTORS
		stop_pwm_hw((motor_all_state_t *)&m_motor_2);

		voltage_sum_m2[0] /= samples;
		voltage_sum_m2[1] /= samples;
		voltage_sum_m2[2] /= samples;

		m_motor_2.m_conf->foc_offsets_voltage_undriven[0] = voltage_sum_m2[0];
		m_motor_2.m_conf->foc_offsets_voltage_undriven[1] = voltage_sum_m2[1];
		m_motor_2.m_conf->foc_offsets_voltage_undriven[2] = voltage_sum_m2[2];
#endif
	}

	// TODO: Make sure that offsets are no more than e.g. 5%, as larger values indicate hardware problems.

	// Enable timeout
	timeout_configure(tout, tout_c, tout_ksw);
	mc_interface_unlock();

	m_dccal_done = true;

	return 1;
}
#else
// WARNING: This calibration routine can only be run when the motor is not spinning.
// For low side shunt hardware with high capacitance mosfets this works a lot better
int mcpwm_foc_dc_cal(bool cal_undriven)
{
	// Wait max 5 seconds for DRV-fault to go away
	int cnt = 0;
	while (IS_DRV_FAULT())
	{
		chThdSleepMilliseconds(1);
		cnt++;
		if (cnt > 5000)
		{
			return -1;
		}
	};

	chThdSleepMilliseconds(1000);

	// Disable timeout
	systime_t tout = timeout_get_timeout_msec();
	float tout_c = timeout_get_brake_current();
	KILL_SW_MODE tout_ksw = timeout_get_kill_sw_mode();
	timeout_reset();
	timeout_configure(60000, 0.0, KILL_SW_MODE_DISABLED);

	// Measure driven offsets
	const float samples = 1000.0;
	float current_sum[3] = {0.0, 0.0, 0.0};
	float voltage_sum[3] = {0.0, 0.0, 0.0};

	TIMER_UPDATE_DUTY_M1(TMR1->pr / 2U, TMR1->pr / 2U, TMR1->pr / 2U);

	stop_pwm_hw((motor_all_state_t *)&m_motor_1);
	PHASE_FILTER_ON();

	// Start PWM on all phases at 50% to get a V0 measurement
	tmr_output_channel_mode_select(TMR1, TMR_SELECT_CHANNEL_1,
								   TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_1C, TRUE);

	tmr_output_channel_mode_select(TMR1, TMR_SELECT_CHANNEL_2,
								   TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_2C, TRUE);

	tmr_output_channel_mode_select(TMR1, TMR_SELECT_CHANNEL_3,
								   TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_3C, TRUE);

	tmr_event_sw_trigger(TMR1, TMR_HALL_SWTRIG);

	chThdSleep(1);

	for (float i = 0; i < samples; i++)
	{
		current_sum[0] += m_motor_1.m_currents_adc[0];
		voltage_sum[0] += ADC_V_L1_VOLTS;
		current_sum[1] += m_motor_1.m_currents_adc[1];
		voltage_sum[1] += ADC_V_L2_VOLTS;
		current_sum[2] += m_motor_1.m_currents_adc[2];
		voltage_sum[2] += ADC_V_L3_VOLTS;
		chThdSleep(1);
	}

	stop_pwm_hw((motor_all_state_t *)&m_motor_1);

	m_motor_1.m_conf->foc_offsets_current[0] = current_sum[0] / samples;
	m_motor_1.m_conf->foc_offsets_current[1] = current_sum[1] / samples;
	m_motor_1.m_conf->foc_offsets_current[2] = current_sum[2] / samples;

	voltage_sum[0] /= samples;
	voltage_sum[1] /= samples;
	voltage_sum[2] /= samples;
	float v_avg = (voltage_sum[0] + voltage_sum[1] + voltage_sum[2]) / 3.0;

	m_motor_1.m_conf->foc_offsets_voltage[0] = voltage_sum[0] - v_avg;
	m_motor_1.m_conf->foc_offsets_voltage[1] = voltage_sum[1] - v_avg;
	m_motor_1.m_conf->foc_offsets_voltage[2] = voltage_sum[2] - v_avg;

	// Measure undriven offsets

	if (cal_undriven)
	{
		chThdSleepMilliseconds(10);

		voltage_sum[0] = 0.0;
		voltage_sum[1] = 0.0;
		voltage_sum[2] = 0.0;

		for (float i = 0; i < samples; i++)
		{
			v_avg = (ADC_V_L1_VOLTS + ADC_V_L2_VOLTS + ADC_V_L3_VOLTS) / 3.0;
			voltage_sum[0] += ADC_V_L1_VOLTS - v_avg;
			voltage_sum[1] += ADC_V_L2_VOLTS - v_avg;
			voltage_sum[2] += ADC_V_L3_VOLTS - v_avg;

			chThdSleep(1);
		}

		stop_pwm_hw((motor_all_state_t *)&m_motor_1);

		voltage_sum[0] /= samples;
		voltage_sum[1] /= samples;
		voltage_sum[2] /= samples;

		m_motor_1.m_conf->foc_offsets_voltage_undriven[0] = voltage_sum[0];
		m_motor_1.m_conf->foc_offsets_voltage_undriven[1] = voltage_sum[1];
		m_motor_1.m_conf->foc_offsets_voltage_undriven[2] = voltage_sum[2];
	}

	// TODO: Make sure that offsets are no more than e.g. 5%, as larger values indicate hardware problems.

	// Enable timeout
	timeout_configure(tout, tout_c, tout_ksw);
	mc_interface_unlock();

	m_dccal_done = true;

	return 1;
}
#endif

void mcpwm_foc_print_state(void)
{
	commands_printf("Mod d:     %.2f", (double)get_motor_now()->m_motor_state.mod_d);
	commands_printf("Mod q:     %.2f", (double)get_motor_now()->m_motor_state.mod_q);
	commands_printf("Mod q flt: %.2f", (double)get_motor_now()->m_motor_state.mod_q_filter);
	commands_printf("Duty:      %.2f", (double)get_motor_now()->m_motor_state.duty_now);
	commands_printf("Vd:        %.2f", (double)get_motor_now()->m_motor_state.vd);
	commands_printf("Vq:        %.2f", (double)get_motor_now()->m_motor_state.vq);
	commands_printf("Phase:     %.2f", (double)get_motor_now()->m_motor_state.phase);
	commands_printf("V_alpha:   %.2f", (double)get_motor_now()->m_motor_state.v_alpha);
	commands_printf("V_beta:    %.2f", (double)get_motor_now()->m_motor_state.v_beta);
	commands_printf("id:        %.2f", (double)get_motor_now()->m_motor_state.id);
	commands_printf("iq:        %.2f", (double)get_motor_now()->m_motor_state.iq);
	commands_printf("id_filter: %.2f", (double)get_motor_now()->m_motor_state.id_filter);
	commands_printf("iq_filter: %.2f", (double)get_motor_now()->m_motor_state.iq_filter);
	commands_printf("id_target: %.2f", (double)get_motor_now()->m_motor_state.id_target);
	commands_printf("iq_target: %.2f", (double)get_motor_now()->m_motor_state.iq_target);
	commands_printf("i_abs:     %.2f", (double)get_motor_now()->m_motor_state.i_abs);
	commands_printf("i_abs_flt: %.2f", (double)get_motor_now()->m_motor_state.i_abs_filter);
	commands_printf("Obs_x1:    %.2f", (double)get_motor_now()->m_observer_state.x1);
	commands_printf("Obs_x2:    %.2f", (double)get_motor_now()->m_observer_state.x2);
	commands_printf("lambda_est:%.4f", (double)get_motor_now()->m_observer_state.lambda_est);
	commands_printf("vd_int:    %.2f", (double)get_motor_now()->m_motor_state.vd_int);
	commands_printf("vq_int:    %.2f", (double)get_motor_now()->m_motor_state.vq_int);
	commands_printf("off_delay: %.2f", (double)get_motor_now()->m_current_off_delay);
}

float mcpwm_foc_get_last_adc_isr_duration(void)
{
	return m_last_adc_isr_duration;
}

void mcpwm_foc_measure_detect_on(void)
{
#if VAR_FSW
	m_is_measurement = true;
	m_fsw_target = 0.0f;
	m_var_f_sw_freq = get_motor_now()->m_conf->foc_f_zv;
#endif
}

void mcpwm_foc_measure_detect_off(void)
{
#if VAR_FSW
	m_fsw_target = 0.0f;
	m_var_f_sw_freq = get_motor_now()->m_conf->foc_f_zv;
	m_is_measurement = false;
#endif
}

#pragma GCC pop_options

void mcpwm_foc_tim_sample_int_handler(void)
{
	if (m_init_done)
	{
		// Generate COM event here for synchronization
		tmr_event_sw_trigger(TMR1, TMR_HALL_SWTRIG);

		virtual_motor_int_handler(
			m_motor_1.m_motor_state.v_alpha,
			m_motor_1.m_motor_state.v_beta);
	}
}

OSAL_IRQ_HANDLER(VectorB0)
{
	OSAL_IRQ_PROLOGUE();
	if (tmr_flag_get(TMR2, TMR_C2_FLAG) != RESET)
	{
		tmr_flag_clear(TMR2, TMR_C2_FLAG);
		mcpwm_foc_tim_sample_int_handler();
	}
	OSAL_IRQ_EPILOGUE();
}

OSAL_IRQ_HANDLER(Vector120)
{
	OSAL_IRQ_PROLOGUE();
	if (dma_interrupt_flag_get(DMA1_FDT1_FLAG) != RESET)
	{
		dma_flag_clear(DMA1_FDT1_FLAG);
		if (mcpwm_adc_irq_armed())
		{
			mcpwm_adc_dma_int_handler(1U << 0);
		}
		else if (mcpwm_foc_init_done())
		{
			mcpwm_foc_adc_int_handler(NULL, 0U);
		}
	}
	if (dma_interrupt_flag_get(DMA1_DTERR1_FLAG) != RESET)
	{
		dma_flag_clear(DMA1_DTERR1_FLAG);
		dma_channel_enable(DMA1_CHANNEL1, FALSE);
		if (mcpwm_adc_irq_armed())
		{
			mcpwm_adc_dma_error_handler();
		}
		else if (mcpwm_foc_init_done())
		{
			tmr_counter_enable(TMR2, FALSE);
			stop_pwm_hw((motor_all_state_t *)&m_motor_1);
		}
	}
	OSAL_IRQ_EPILOGUE();
}

OSAL_IRQ_HANDLER(Vector124)
{
	OSAL_IRQ_PROLOGUE();
	if (dma_interrupt_flag_get(DMA1_FDT2_FLAG) != RESET)
	{
		dma_flag_clear(DMA1_FDT2_FLAG);
		mcpwm_adc_dma_int_handler(1U << 1);
	}
	if (dma_interrupt_flag_get(DMA1_DTERR2_FLAG) != RESET)
	{
		dma_flag_clear(DMA1_DTERR2_FLAG);
		dma_channel_enable(DMA1_CHANNEL2, FALSE);
		mcpwm_adc_dma_error_handler();
	}
	OSAL_IRQ_EPILOGUE();
}

OSAL_IRQ_HANDLER(Vector128)
{
	OSAL_IRQ_PROLOGUE();
	if (dma_interrupt_flag_get(DMA1_FDT3_FLAG) != RESET)
	{
		dma_flag_clear(DMA1_FDT3_FLAG);
		mcpwm_adc_dma_int_handler(1U << 2);
	}
	if (dma_interrupt_flag_get(DMA1_DTERR3_FLAG) != RESET)
	{
		dma_flag_clear(DMA1_DTERR3_FLAG);
		dma_channel_enable(DMA1_CHANNEL3, FALSE);
		mcpwm_adc_dma_error_handler();
	}
	OSAL_IRQ_EPILOGUE();
}

OSAL_IRQ_HANDLER(Vector88)
{
	OSAL_IRQ_PROLOGUE();
	bool overflow = false;
	if (adc_flag_get(ADC1, ADC_PCCE_FLAG) != RESET)
	{
		adc_flag_clear(ADC1, ADC_PCCE_FLAG);
		if (mcpwm_adc_irq_armed())
		{
			mc_interface_adc_inj_int_handler();
		}
	}

	if (adc_flag_get(ADC1, ADC_OCCO_FLAG) != RESET)
	{
		adc_flag_clear(ADC1, ADC_OCCO_FLAG);
		overflow = true;
	}
	if (adc_flag_get(ADC2, ADC_OCCO_FLAG) != RESET)
	{
		adc_flag_clear(ADC2, ADC_OCCO_FLAG);
		overflow = true;
	}
	if (adc_flag_get(ADC3, ADC_OCCO_FLAG) != RESET)
	{
		adc_flag_clear(ADC3, ADC_OCCO_FLAG);
		overflow = true;
	}
	if (overflow)
	{
		if (mcpwm_adc_irq_armed())
		{
			mcpwm_adc_dma_error_handler();
		}
		else if (mcpwm_foc_init_done())
		{
			dma_channel_enable(DMA1_CHANNEL1, FALSE);
			tmr_counter_enable(TMR2, FALSE);
			stop_pwm_hw((motor_all_state_t *)&m_motor_1);
		}
	}
	OSAL_IRQ_EPILOGUE();
}

/**
 * @brief mcpwm_foc_adc_int_handler - FOC ADC 转换完成中断处理函数（核心控制入口）
 *
 * 触发时机：每个 PWM 周期的 ADC 采样结束后，由 DMA/ADC 中断自动调用。
 * 执行频率：等于 PWM 开关频率（foc_f_zv），典型值 20~50 kHz。
 *
 * 本函数是整个 FOC 控制链路的调度核心，按顺序完成以下工作：
 *   1. 确定当前 PWM 矢量（V0 或 V7），分配双电机指针
 *   2. HFI V7 矢量电流预采样与占空比预写入（用于高频注入算法）
 *   3. 根据采样模式和矢量方向决定是否提前返回
 *   4. 计算控制时间步长 dt
 *   5. V0_V7_INTERPOL 模式：对另一个电机的空间矢量相位做插值并更新 PWM
 *   6. 频率分频器：降低实际控制循环速率
 *   7. 喂看门狗 + 触发 AD2S1205 解角器采样
 *   8. 读取三相 ADC 电流原始值，校准偏置，换算为安培
 *   9. 根据 foc_current_sample_mode 选择最佳电流采样策略
 *  10. Clarke 变换（α/β 域变换）
 *  11. 编码器/霍尔/无感观测器相位融合
 *  12. MTPA 最大转矩每安策略 + 弱磁电流叠加
 *  13. 多重电流限幅（输入电流、电机电流、合矢量幅值）
 *  14. 调用 control_current() 完成 Park 变换、PI 控制、SVM 输出
 *  15. 电机未运行时的观测器跟踪与反电动势预加载
 *  16. 速度 PLL 估算、转速计更新、位置角跟踪
 *  17. 释放 AD2S1205 采样信号、调用计时 ISR、记录中断耗时
 *
 * @param p      未使用（占位参数，ChibiOS ADC 回调接口要求）
 * @param flags  未使用（占位参数，ChibiOS ADC 回调接口要求）
 */
void mcpwm_foc_adc_int_handler(void *p, uint32_t flags)
{
	// 抑制编译器"未使用参数"警告（ChibiOS 回调接口固定签名，实际不使用这两个参数）
	(void)p;
	(void)flags;

	// =========================================================================
	// 步骤 1：记录中断起始时刻，用于后续计算本次 ISR 的实际执行耗时
	// =========================================================================
	uint32_t t_start = timer_time_now();

	// =========================================================================
	// 步骤 2：判断当前 PWM 矢量方向（V7 还是 V0）
	// =========================================================================
	// TIM1->CR1 的 TIM_CR1_DIR 位：0 = 向上计数（对应 V7 矢量，三相全高）
	//                               1 = 向下计数（对应 V0 矢量，三相全低）
	// 向上计数到顶部（ARR）时触发 ADC，此时三相全为高电平 = V7 矢量
	// 向下计数到底部（0）时触发 ADC，此时三相全为低电平 = V0 矢量
	bool is_v7 = (TMR1->ctrl1_bit.cnt_dir & 1U) == 0U;
	bool is_second_motor = false;
	// norm_curr_ofs：在 ADC_curr_raw[] 中的偏移量（双电机时电机2偏移3个位置）
	int norm_curr_ofs = 0;

#ifdef HW_HAS_DUAL_MOTORS
	// =========================================================================
	// 步骤 3（双电机）：利用 is_v7 区分电机1/电机2
	// =========================================================================
	// 双电机模式下 TIM1（电机1）和 TIM8（电机2）共用同一 ADC 中断。
	// TIM1 向上计数到顶（V7）时中断 → 处理电机2（因时序错位半个周期）
	// TIM1 向下计数到底（V0）时中断 → 处理电机1
	// 注意：双电机模式中 is_v7 在这里被重置为 false，因此后续的相位分流逻辑
	// 不再区分 V7/V0，两个电机都在各自的计数底部采样。
	is_second_motor = is_v7;
	is_v7 = false;
	// 电机2的原始电流数据存放在 ADC_curr_raw[3..5]，电机1在[0..2]
	norm_curr_ofs = is_second_motor ? 3 : 0;
	motor_all_state_t *motor_now = is_second_motor ? (motor_all_state_t *)&m_motor_2 : (motor_all_state_t *)&m_motor_1;
	motor_all_state_t *motor_other = is_second_motor ? (motor_all_state_t *)&m_motor_1 : (motor_all_state_t *)&m_motor_2;
	// m_isr_motor：全局标志，表示当前中断正在处理哪个电机（用于调试/诊断）
	m_isr_motor = is_second_motor ? 2 : 1;
#ifdef HW_HAS_3_SHUNTS
	// 3 分流模式下需要访问对应定时器的 CCR 寄存器来判断最优采样相
	volatile tmr_type *tim = TMR1;
#endif
#else
	// =========================================================================
	// 步骤 3（单电机）：始终处理电机1
	// =========================================================================
	motor_all_state_t *motor_other = (motor_all_state_t *)&m_motor_1;
	motor_all_state_t *motor_now = (motor_all_state_t *)&m_motor_1;
	;
	m_isr_motor = 1;
#ifdef HW_HAS_3_SHUNTS
	volatile tmr_type *tim = TMR1;
#endif
#endif

	// 获取当前电机和另一电机的配置快照指针（ISR 中避免反复解引用）
	mc_configuration *conf_now = motor_now->m_conf;
	mc_configuration *conf_other = motor_other->m_conf;

	// skip_interpolation：若另一个电机上次控制循环使用了 HFI，跳过插值更新
	// 避免 HFI 采样期间错误地更新空间矢量调制
	bool skip_interpolation = motor_other->m_cc_was_hfi;

	// =========================================================================
	// 步骤 4：HFI V7 矢量预更新（为另一个电机采集 V7 矢量时刻的电流样本）
	// =========================================================================
	// m_duty_next_set：由 control_current() 在上一周期设置，表示"下一 V7 时刻
	// 需要写入新占空比并同步采集电流"。HFI 算法需要在 V7 矢量时刻注入高频电压
	// 并采集响应电流，以便通过微分计算电感差异来估算转子位置。
	if (motor_other->m_duty_next_set)
	{
		motor_other->m_duty_next_set = false;
		skip_interpolation = true;
#ifdef HW_HAS_DUAL_MOTORS
		float curr0;
		float curr1;

		if (is_second_motor)
		{
			// 当前处理电机2，因此 motor_other = 电机1
			// 读取电机1的相电流，并扣除直流偏置，换算为安培
			curr0 = (GET_CURRENT1() - conf_other->foc_offsets_current[0]) * FAC_CURRENT1;
			curr1 = (GET_CURRENT2() - conf_other->foc_offsets_current[1]) * FAC_CURRENT2;
			// 同步写入电机1（motor_other）的下一拍占空比，触发 HFI 注入
			TIMER_UPDATE_DUTY_M1(motor_other->m_duty1_next, motor_other->m_duty2_next, motor_other->m_duty3_next);
		}
		else
		{
			// 当前处理电机1，motor_other = 电机2
			curr0 = (GET_CURRENT1_M2() - conf_other->foc_offsets_current[0]) * FAC_CURRENT1_M2;
			curr1 = (GET_CURRENT2_M2() - conf_other->foc_offsets_current[1]) * FAC_CURRENT2_M2;
			TIMER_UPDATE_DUTY_M2(motor_other->m_duty1_next, motor_other->m_duty2_next, motor_other->m_duty3_next);
		}
#else
		// 单电机模式：motor_other 也是 m_motor_1，但此分支实际上只在双电机时激活
		float curr0 = (GET_CURRENT1() - conf_other->foc_offsets_current[0]) * FAC_CURRENT1;
		float curr1 = (GET_CURRENT2() - conf_other->foc_offsets_current[1]) * FAC_CURRENT2;

		TIMER_UPDATE_DUTY_M1(motor_other->m_duty1_next, motor_other->m_duty2_next, motor_other->m_duty3_next);
#ifdef HW_HAS_DUAL_PARALLEL
		// 双并联电机（电流叠加方案）同样需要更新 M2 的占空比
		TIMER_UPDATE_DUTY_M2(motor_other->m_duty1_next, motor_other->m_duty2_next, motor_other->m_duty3_next);
#endif
#endif

		// 将采集到的电流存储为 α/β 分量（简化 Clarke：i_β 由 i_a、i_b 推导）
		// 这些值将在下一拍 HFI 处理时使用（i_alpha_sample_next / i_beta_sample_next）
		motor_other->m_i_alpha_sample_next = curr0;
		motor_other->m_i_beta_sample_next = ONE_BY_SQRT3 * curr0 + TWO_BY_SQRT3 * curr1;
	}

	bool do_return = false;

	// =========================================================================
	// 步骤 5：判断是否应提前返回（非相位分流模式或单电机 V7 矢量跳过）
	// =========================================================================
#ifndef HW_HAS_DUAL_MOTORS
#ifdef HW_HAS_PHASE_SHUNTS
	// 相位分流硬件（电流传感器直接在相线上）：
	// - V0_V7 模式：V7 和 V0 矢量时刻都需要采样，不跳过
	// - 其它模式：V7 矢量时刻电流无法有效采样，跳过此次中断
	if (conf_now->foc_control_sample_mode != FOC_CONTROL_SAMPLE_MODE_V0_V7 && is_v7)
	{
		do_return = true;
	}
#else
	// 非相位分流（母线分流）：只使用 V0 矢量时刻（计数器向下归零时）采样
	// V7 矢量时刻（计数器向上到顶部）不采样，直接返回
	if (is_v7)
	{
		do_return = true;
	}
#endif
#endif

	// =========================================================================
	// 步骤 6：变频控制 - 根据电机转速动态调整开关频率
	// =========================================================================
#if VAR_FSW
// VAR_FSW: Variable switching frequency based on motor speed
#ifndef HW_HAS_DUAL_MOTORS

#if defined(VAR_F_SW_MODE)
	{
		float speed = fabsf(mcpwm_foc_get_rpm());
		if (m_is_measurement == false &&
			// 	conf_now->foc_sensor_mode != FOC_SENSOR_MODE_HFI &&
			(motor_now->m_control_mode == CONTROL_MODE_DUTY ||
			 motor_now->m_control_mode == CONTROL_MODE_NONE ||
			 motor_now->m_control_mode == CONTROL_MODE_CURRENT ||
			 motor_now->m_control_mode == CONTROL_MODE_CURRENT_BRAKE ||
			 motor_now->m_control_mode == CONTROL_MODE_SPEED ||
			 motor_now->m_control_mode == CONTROL_MODE_HANDBRAKE ||
			 motor_now->m_control_mode == CONTROL_MODE_POS))
		{

#if VAR_F_SW_MODE == 1
			{
				// FSW 调度：使用上面计算得到的 speed (PLL 输出的绝对 RPM)，用单独一阶低通得到调度输入 m_n_fsw。
				// alpha = dt / (tau + dt)，其中 dt = 1 / f_sw_applied（m_var_f_sw_freq）
				float n_raw = speed;
				float dt_sched = (m_var_f_sw_freq > 1e-6f) ? (1.0f / m_var_f_sw_freq) : (1.0f / conf_now->foc_f_zv);
				float alpha = dt_sched / (FSW_SCHED_TAU + dt_sched);
				m_n_fsw += alpha * (n_raw - m_n_fsw);

				if (m_n_fsw < 2400.0f)
				{
					m_fsw_target = 4000.0f;
				}
				else if (m_n_fsw < 2550.0f)
				{
					m_fsw_target = 4800.0f;
				}
				else if (m_n_fsw < 2700.0f)
				{
					m_fsw_target = 5000.0f;
				}
				else if (m_n_fsw < 2850.0f)
				{
					m_fsw_target = 5200.0f;
				}
				else if (m_n_fsw < 3000.0f)
				{
					m_fsw_target = 5400.0f;
				}
				else if (m_n_fsw < 3150.0f)
				{
					m_fsw_target = 5600.0f;
				}
				else if (m_n_fsw < 3300.0f)
				{
					m_fsw_target = 5800.0f;
				}
				else if (m_n_fsw < 3450.0f)
				{
					m_fsw_target = 6000.0f;
				}
				else if (m_n_fsw < 3600.0f)
				{
					m_fsw_target = 6200.0f;
				}
				else if (m_n_fsw < 3750.0f)
				{
					m_fsw_target = 6400.0f;
				}
				else if (m_n_fsw < 3900.0f)
				{
					m_fsw_target = 6600.0f;
				}
				else if (m_n_fsw < 4050.0f)
				{
					m_fsw_target = 6800.0f;
				}
				else if (m_n_fsw < 4200.0f)
				{
					m_fsw_target = 7000.0f;
				}
				else if (m_n_fsw < 4350.0f)
				{
					m_fsw_target = 7200.0f;
				}
				else if (m_n_fsw < 4500.0f)
				{
					m_fsw_target = 7400.0f;
				}
				else if (m_n_fsw < 4650.0f)
				{
					m_fsw_target = 7600.0f;
				}
				else if (m_n_fsw < 4800.0f)
				{
					m_fsw_target = 7800.0f;
				}
				else if (m_n_fsw < 4950.0f)
				{
					m_fsw_target = 8000.0f;
				}
				else
				{
					m_fsw_target = conf_now->foc_f_zv;
				}
			}
#elif VAR_F_SW_MODE == 2
			{
				float n_raw = speed;
				float dt_sched = (m_var_f_sw_freq > 1e-6f) ? (1.0f / m_var_f_sw_freq) : (1.0f / conf_now->foc_f_zv);
				float alpha = dt_sched / (FSW_SCHED_TAU + dt_sched);
				m_n_fsw += alpha * (n_raw - m_n_fsw);

				// speed 单位 ERPM：30Hz=1800, 50Hz=3000
				if (m_n_fsw < 3600.0f)
				{
					m_fsw_target = 6000.0f;
				}
				else if (m_n_fsw < 6000.0f)
				{
					m_fsw_target = 6000.0f + (m_n_fsw - 3600.0f) / 2400.0f * 2000.0f;
				}
				else
				{
					m_fsw_target = conf_now->foc_f_zv;
				}
			}
#endif
		}
		else
		{
			m_fsw_target = 0.0f;
			m_var_f_sw_freq = conf_now->foc_f_zv;
		}
	}
#endif

#else
	m_fsw_target = 0.0f;
	m_var_f_sw_freq = conf_now->foc_f_zv;
#endif

#ifndef VAR_F_SW_MODE
	m_fsw_target = 0.0f;
	m_var_f_sw_freq = conf_now->foc_f_zv;
#endif
#else
	m_var_f_sw_freq = conf_now->foc_f_zv;
#endif

	// =========================================================================
	// 步骤 7：计算控制时间步长 dt
	// =========================================================================
#ifdef HW_HAS_PHASE_SHUNTS
	float dt;
	if (conf_now->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7)
	{
		// V0_V7 双采样模式：V7 和 V0 各触发一次中断，每次触发间隔 = 1/fzv
		// dt = 1 / fzv（一个完整 PWM 周期）
		dt = 1.0 / m_var_f_sw_freq;
	}
	else
	{
		// 非双采样模式：每两次 PWM 周期才触发一次控制（仅 V0 触发），dt = 2/fzv
		dt = 1.0 / (m_var_f_sw_freq / 2.0);
	}
#else
	// 非相位分流：仅 V0 矢量时触发，dt = 2/fzv
	float dt = 1.0 / (m_var_f_sw_freq / 2.0);
#endif

	// =========================================================================
	// 步骤 7：V0_V7_INTERPOL 插值更新（对另一个电机做相位线性插值并写入 PWM）
	// =========================================================================
	// FOC_CONTROL_SAMPLE_MODE_V0_V7_INTERPOL：
	//   当 motor_other 工作于此模式时，在本次 ADC 中断（处理 motor_now 的时刻）
	//   额外为 motor_other 计算一个相位插值点，更新其空间矢量分量，并将结果
	//   立即写入定时器 CCR 寄存器，让 motor_other 的电压矢量在本拍就能精确对齐。
	//   这种技术可将两个电机的实际控制带宽提升为 ADC 中断频率，而非各自控制循环频率。
	if (conf_other->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7_INTERPOL && !skip_interpolation)
	{
		// 用速度前馈预测 motor_other 在 dt/2 后的相位角（线性插值）
		float interpolated_phase = motor_other->m_motor_state.phase + motor_other->m_speed_est_fast * dt * 0.5;
		utils_norm_angle_rad(&interpolated_phase);

		float s, c;
		// 根据插值相位重新计算 sin/cos（比查表精度更高）
		utils_fast_sincos_better(interpolated_phase, &s, &c);

		volatile motor_state_t *state_m = &(motor_other->m_motor_state);
		// 更新相位 sin/cos 到插值时刻
		state_m->phase_sin = s;
		state_m->phase_cos = c;
		// 逆 Park 变换：将 d/q 轴调制量旋转到 α/β 坐标（用插值相位，非上拍相位）
		state_m->mod_alpha_raw = c * state_m->mod_d - s * state_m->mod_q;
		state_m->mod_beta_raw = c * state_m->mod_q + s * state_m->mod_d;

		// 空间矢量调制：由 mod_alpha / mod_beta 计算三相占空比
		uint32_t duty1, duty2, duty3, top;
		top = TMR1->pr;
		foc_svm(state_m->mod_alpha_raw, state_m->mod_beta_raw, conf_now->l_max_duty,
				top, &duty1, &duty2, &duty3, (uint32_t *)&state_m->svm_sector);

		// 将插值计算出的占空比立即写入 motor_other 对应的定时器 CCR 寄存器
#ifdef HW_HAS_DUAL_MOTORS
		if (is_second_motor)
		{
			// 当前处理电机2，motor_other = 电机1 → 写入 TIM1 CCR（M1 通道）
			TIMER_UPDATE_DUTY_M1(duty1, duty2, duty3);
#ifdef HW_HAS_DUAL_PARALLEL
			TIMER_UPDATE_DUTY_M2(duty1, duty2, duty3);
#endif
		}
		else
		{
			// 当前处理电机1，motor_other = 电机2 → 写入 TIM8 CCR（M2 通道）
#ifndef HW_HAS_DUAL_PARALLEL
			TIMER_UPDATE_DUTY_M2(duty1, duty2, duty3);
#endif
		}
#else
		TIMER_UPDATE_DUTY_M1(duty1, duty2, duty3);
#endif
	}

	// =========================================================================
	// 步骤 8：若之前设置了 do_return 标志，立即退出（此次中断不做控制计算）
	// =========================================================================
	if (do_return)
	{
		return;
	}

	// =========================================================================
	// 步骤 9：控制循环频率分频器（可选，降低实际控制循环速率）
	// =========================================================================
	// FOC_CONTROL_LOOP_FREQ_DIVIDER 通常定义为 1（即不分频，每次 ADC 中断都控制）。
	// 若设置为 N，则每 N 次中断才执行一次控制计算，dt 也相应放大 N 倍，
	// 以保持积分器和观测器的时间精度。
#if FOC_CONTROL_LOOP_FREQ_DIVIDER > 1
	static int skip = 0;
	if (++skip == FOC_CONTROL_LOOP_FREQ_DIVIDER)
	{
		skip = 0;
	}
	else
	{
		return;
	}

	// This has to be done for the skip function to have any chance at working with the
	// observer and control loops.
	// TODO: Test this.
	dt *= (float)FOC_CONTROL_LOOP_FREQ_DIVIDER;
#endif

	// =========================================================================
	// 步骤 10：喂看门狗计时器（防止 ISR 超时触发 MCPWM 线程看门狗故障）
	// =========================================================================
	timeout_feed_WDT(THREAD_MCPWM);

#ifdef AD2S1205_SAMPLE_GPIO
	// =========================================================================
	// 步骤 11：触发 AD2S1205 旋转变压器解角器采样（下降沿锁存当前角度）
	// =========================================================================
	// AD2S1205 采用边沿触发：拉低 SAMPLE 引脚 → 解角器锁存当前角度到内部寄存器
	// 后续 SPI 读取将返回本次锁存值（在函数末尾释放该引脚）
	palClearPad(AD2S1205_SAMPLE_GPIO, AD2S1205_SAMPLE_PIN);
#endif

	// =========================================================================
	// 步骤 12：读取三相 ADC 原始电流值（12 位，范围 0-4095）
	// =========================================================================
	float curr0 = 0;
	float curr1 = 0;
	float curr2 = 0;

	// GET_CURRENT1/2/3 宏：从 ADC 采样缓冲区读取对应相的原始采样值（0~4095）
	if (is_second_motor)
	{
		curr0 = GET_CURRENT1_M2();
		curr1 = GET_CURRENT2_M2();
		curr2 = GET_CURRENT3_M2();
	}
	else
	{
		curr0 = GET_CURRENT1();
		curr1 = GET_CURRENT2();
		curr2 = GET_CURRENT3();
	}

#ifdef HW_HAS_DUAL_PARALLEL
	// =========================================================================
	// 步骤 13（双并联模式）：将两路驱动器的同相电流叠加
	// =========================================================================
	// 双并联模式中两台驱动器并联驱动同一电机，两路分流电阻采集的是各自一半的电流，
	// 将它们相加后才是流过电机的总电流
	curr0 += GET_CURRENT1_M2();
	curr1 += GET_CURRENT2_M2();
	curr2 += GET_CURRENT3_M2();
#endif

	// =========================================================================
	// 步骤 14：保存原始 ADC 读数（用于后续原始采样模式读取）
	// =========================================================================
	motor_now->m_currents_adc[0] = curr0;
	motor_now->m_currents_adc[1] = curr1;
	motor_now->m_currents_adc[2] = curr2;

	// =========================================================================
	// 步骤 15：减去直流偏置，将原始值平移到以零为中心
	// =========================================================================
	// foc_offsets_current[0/1/2]：各相的 ADC 零电流基准值（理想值约为 2048）。
	// 减去偏置后：负电流为负值，正电流为正值，零电流约为 0。
	curr0 -= conf_now->foc_offsets_current[0];
	curr1 -= conf_now->foc_offsets_current[1];
	curr2 -= conf_now->foc_offsets_current[2];

	// 存储偏置后的原始 ADC 值供外部查询（RAW 采样模式）
	ADC_curr_raw[0 + norm_curr_ofs] = curr0;
	ADC_curr_raw[1 + norm_curr_ofs] = curr1;
	ADC_curr_raw[2 + norm_curr_ofs] = curr2;

#ifdef HW_HAS_3_SHUNTS
	// =========================================================================
	// 步骤 16（3 分流）：计算三相不平衡量（用于传感器故障检测）
	// =========================================================================
	// 理想三相系统满足 ia + ib + ic = 0，若三分流采样正常则和接近 0。
	// 该值过大说明至少一路传感器存在偏置错误或硬件故障。
	motor_now->m_curr_unbalance = curr0 + curr1 + curr2;
#endif

	// =========================================================================
	// 步骤 17：将偏置后的 ADC 值乘以标定系数，换算为安培（A）
	// =========================================================================
	// FAC_CURRENT1/2/3 = (VREF / 4096) / Rsense / Gain
	// 其中 VREF 为 ADC 参考电压，Rsense 为分流电阻值，Gain 为运放增益
	if (is_second_motor)
	{
		curr0 *= FAC_CURRENT1_M2;
		curr1 *= FAC_CURRENT2_M2;
		curr2 *= FAC_CURRENT3_M2;
	}
	else
	{
		curr0 *= FAC_CURRENT1;
		curr1 *= FAC_CURRENT2;
		curr2 *= FAC_CURRENT3;
	}

#ifndef HW_HAS_3_SHUNTS
	// =========================================================================
	// 步骤 18（2 分流）：由基尔霍夫电流定律推算第三相电流
	// =========================================================================
	// 2 分流硬件只测量两相，第三相由 ia + ib + ic = 0 推导：ic = -(ia + ib)
	// 此处 curr0=ia, curr1=ib, curr2 被计算为 ic
	curr2 = -(curr0 + curr1);
#endif

	// =========================================================================
	// 步骤 19：定义分流选择阈值
	// =========================================================================
	// SHUNT_PICK_THR：PWM 占空比（CCR 值）低于此阈值时认为该相零矢量时间过短，
	// 采样窗口不足，不宜使用该相的电流数据（可能包含开关噪声）。
	// 需选择占空比较长（CCR 值较大或与 ARR 差值较大）的相来推导最短相电流。
#define SHUNT_PICK_THR 900

#ifdef HW_HAS_3_SHUNTS
	// 3 分流默认使用完整 Clarke（all three currents valid）
	bool full_clarke = true;
#else
	// 2 分流只有两相，始终使用简化 Clarke（只需 ia、ib）
	bool full_clarke = false;
#endif

	// =========================================================================
	// 步骤 20：根据 foc_current_sample_mode 选择最佳电流采样策略
	// =========================================================================
	// 三种模式决定了如何利用三相 ADC 采样值，以在不同调制深度下都获得足够精度：
	//   • HIGH_CURRENT：大电流模式，优先测量最小两相，由最小两相推算最大电流相
	//   • LONGEST_ZERO：最长零矢量模式，选择零矢量持续时间最长的相进行测量
	//   • BEST_SENSOR：最佳传感器模式（已用 #if 0 禁用，保留参考）
#ifdef HW_HAS_3_SHUNTS
	if (conf_now->foc_current_sample_mode == FOC_CURRENT_SAMPLE_MODE_HIGH_CURRENT)
	{
		// =====================================================================
		// HIGH_CURRENT 模式：优先测量幅值最小的两相，用 KCL 推算最大相
		// =====================================================================
		// 大电流时流过传感器的峰值电流可能超过 ADC 满量程，会导致截幅失真。
		// 而最大电流相的电流恰好可以从另外两相（较小）准确测量后相减得到，
		// 从而在不增加硬件量程的情况下提高大电流测量精度。
		full_clarke = false;

		// 找出三相中绝对值最大的那一相，该相由另外两相推算（避免超量程失真）
		// in order to be able to measure higher currents.
		const float i0_abs = fabsf(curr0);
		const float i1_abs = fabsf(curr1);
		const float i2_abs = fabsf(curr2);

		// 找出绝对值最大的相，用另外两相（较小、测量更准确）的和取反推算该相
		if (i0_abs > i1_abs && i0_abs > i2_abs)
		{
			// 相0（A相）电流最大，由 B+C 推算：ia = -(ib + ic)
			curr0 = -(curr1 + curr2);
		}
		else if (i1_abs > i0_abs && i1_abs > i2_abs)
		{
			// 相1（B相）电流最大，由 A+C 推算：ib = -(ia + ic)
			curr1 = -(curr0 + curr2);
		}
		else if (i2_abs > i0_abs && i2_abs > i1_abs)
		{
			// 相2（C相）电流最大，由 A+B 推算：ic = -(ia + ib)
			curr2 = -(curr0 + curr1);
		}
	}
	else if (conf_now->foc_current_sample_mode == FOC_CURRENT_SAMPLE_MODE_LONGEST_ZERO)
	{
		// =====================================================================
		// LONGEST_ZERO 模式：选用占空比最小（零矢量时间最长）的相来推算其他相
		// =====================================================================
		// CCR 值小 → 对应相下桥导通时间长 → 零矢量（V0）窗口更宽 → 采样窗口充裕。
		// 但若有任意一相的 CCR 过小（< SHUNT_PICK_THR），说明至少一相零矢量太短，
		// 需要切换为通过 KCL 推算占空比最大相的电流（测量精度更高的两相计算之）。
#ifdef HW_HAS_PHASE_SHUNTS
		if (is_v7)
		{
			// V7 矢量时刻（向上计数顶部）：CCR 值小 = 该相占空比低 = V7 窗口短
			// 窗口过短时切换为推算最小 CCR 相的电流
			if (tim->CCR1 < SHUNT_PICK_THR ||
				tim->CCR2 < SHUNT_PICK_THR ||
				tim->CCR3 < SHUNT_PICK_THR)
			{
				full_clarke = false;

				// 选 CCR 最小的相，该相由另外两相推算（V7 时该相零矢量最短）
				if (tim->CCR1 < tim->CCR2 && tim->CCR1 < tim->CCR3)
				{
					curr0 = -(curr1 + curr2);
				}
				else if (tim->CCR2 < tim->CCR1 && tim->CCR2 < tim->CCR3)
				{
					curr1 = -(curr0 + curr2);
				}
				else if (tim->CCR3 < tim->CCR1 && tim->CCR3 < tim->CCR2)
				{
					curr2 = -(curr0 + curr1);
				}
			}
		}
		else
		{
			// V0 矢量时刻（向下计数底部）：CCR 值大 = 该相占空比高 = V0 窗口短
			// 窗口过短时切换为推算最大 CCR 相的电流
			if (tim->CCR1 > (tim->ARR - SHUNT_PICK_THR) ||
				tim->CCR2 > (tim->ARR - SHUNT_PICK_THR) ||
				tim->CCR3 > (tim->ARR - SHUNT_PICK_THR))
			{
				full_clarke = false;

				// 选 CCR 最大的相，该相由另外两相推算（V0 时该相零矢量最短）
				if (tim->CCR1 > tim->CCR2 && tim->CCR1 > tim->CCR3)
				{
					curr0 = -(curr1 + curr2);
				}
				else if (tim->CCR2 > tim->CCR1 && tim->CCR2 > tim->CCR3)
				{
					curr1 = -(curr0 + curr2);
				}
				else if (tim->CCR3 > tim->CCR1 && tim->CCR3 > tim->CCR2)
				{
					curr2 = -(curr0 + curr1);
				}
			}
		}
#else
		// 非相位分流（只在 V0 时采样）：同 V0 分支逻辑
		if (tim->CCR1 > (tim->ARR - SHUNT_PICK_THR) ||
			tim->CCR2 > (tim->ARR - SHUNT_PICK_THR) ||
			tim->CCR3 > (tim->ARR - SHUNT_PICK_THR))
		{
			full_clarke = false;

			if (tim->CCR1 > tim->CCR2 && tim->CCR1 > tim->CCR3)
			{
				curr0 = -(curr1 + curr2);
			}
			else if (tim->CCR2 > tim->CCR1 && tim->CCR2 > tim->CCR3)
			{
				curr1 = -(curr0 + curr2);
			}
			else if (tim->CCR3 > tim->CCR1 && tim->CCR3 > tim->CCR2)
			{
				curr2 = -(curr0 + curr1);
			}
		}
#endif
	}
	else if (conf_now->foc_current_sample_mode == FOC_CURRENT_SAMPLE_MODE_BEST_SENSOR)
	{
		// =====================================================================
		// BEST_SENSOR 模式（已禁用，保留作参考）
		// =====================================================================
		// 思路：根据预测相位角计算每相电流的理论值，选择当前调制状态下信噪比最佳
		// 的传感器（CCR 最极端的相），并用其他相的理论值（通过 sin/cos 投影计算）
		// 替换可信度较低的相。此方法理论上比 LONGEST_ZERO 更准确，但实测效果不稳定。
		// 目前以 #if 0 完整禁用，保留代码作历史参考。
#if 0
#ifdef HW_HAS_PHASE_SHUNTS
		if (is_v7) {
			if (tim->CCR1 < SHUNT_PICK_THR ||
				tim->CCR2 < SHUNT_PICK_THR ||
				tim->CCR3 < SHUNT_PICK_THR) {

				full_clarke = false;
				float phase_next = motor_now->m_motor_state.phase + motor_now->m_speed_est_fast * dt;

				if (tim->CCR1 >= tim->CCR2 && tim->CCR1 >= tim->CCR3) {
					// Curr 0 is best
					curr1 = curr0 * utils_fast_cos(phase_next + DEG2RAD_f(120.0)) / utils_fast_cos(phase_next);
					curr2 = -(curr0 + curr1);
				} else if (tim->CCR2 >= tim->CCR1 && tim->CCR2 >= tim->CCR3) {
					// Curr 1 is best
					curr0 = curr1 * utils_fast_cos(phase_next) / utils_fast_cos(phase_next - DEG2RAD_f(120.0));
					curr2 = -(curr0 + curr1);
				} else if (tim->CCR3 >= tim->CCR1 && tim->CCR3 >= tim->CCR2) {
					// Curr 2 is best
					curr0 = curr2 * utils_fast_cos(phase_next) / utils_fast_cos(phase_next + DEG2RAD_f(120.0));
					curr1 = -(curr0 + curr2);
				}
			}
		} else {
			if (tim->CCR1 > (tim->ARR - SHUNT_PICK_THR) ||
				tim->CCR2 > (tim->ARR - SHUNT_PICK_THR) ||
				tim->CCR3 > (tim->ARR - SHUNT_PICK_THR)) {

				full_clarke = false;
				float phase_next = motor_now->m_motor_state.phase + motor_now->m_speed_est_fast * dt;

				if (tim->CCR1 <= tim->CCR2 && tim->CCR1 <= tim->CCR3) {
					// Curr 0 is best
					curr1 = curr0 * utils_fast_cos(phase_next - DEG2RAD_f(120.0)) / utils_fast_cos(phase_next);
//					curr1 = motor_now->m_motor_state.i_abs * utils_fast_sin(-phase_next - DEG2RAD_f(120.0));
					curr2 = -(curr0 + curr1);
				} else if (tim->CCR2 <= tim->CCR1 && tim->CCR2 <= tim->CCR3) {
					// Curr 1 is best
					curr0 = curr1 * utils_fast_cos(phase_next) / utils_fast_cos(phase_next - DEG2RAD_f(120.0));
//					curr0 = motor_now->m_motor_state.i_abs * utils_fast_sin(-phase_next);
					curr2 = -(curr0 + curr1);
				} else if (tim->CCR3 <= tim->CCR1 && tim->CCR3 <= tim->CCR2) {
					// Curr 2 is best
					curr0 = curr2 * utils_fast_cos(phase_next) / utils_fast_cos(phase_next + DEG2RAD_f(120.0));
//					curr0 = motor_now->m_motor_state.i_abs * utils_fast_sin(-phase_next);
					curr1 = -(curr0 + curr2);
				}
			}
		}
#else
		if (tim->CCR1 > (tim->ARR - SHUNT_PICK_THR) ||
			tim->CCR2 > (tim->ARR - SHUNT_PICK_THR) ||
			tim->CCR3 > (tim->ARR - SHUNT_PICK_THR)) {

			full_clarke = false;

			float s = motor_now->m_motor_state.phase_sin;
			float c = motor_now->m_motor_state.phase_cos;

			float predict_ia = c * motor_now->m_motor_state.id - s * motor_now->m_motor_state.iq;
			float predict_ib  = c * motor_now->m_motor_state.iq + s * motor_now->m_motor_state.id;

			if (tim->CCR1 <= tim->CCR2 && tim->CCR1 <= tim->CCR3) {
				// Curr 0 is best
				curr1 = -0.5 * predict_ia + SQRT3_BY_2 * predict_ib;
				curr2 = -(curr0 + curr1);
			} else if (tim->CCR2 <= tim->CCR1 && tim->CCR2 <= tim->CCR3) {
				// Curr 1 is best
				curr0 = predict_ia;
				curr2 = -(curr0 + curr1);
			} else if (tim->CCR3 <= tim->CCR1 && tim->CCR3 <= tim->CCR2) {
				// Curr 2 is best
//				curr0 = predict_ia;
//				curr1 = -(curr0 + curr2);

				curr1 = -0.5 * predict_ia + SQRT3_BY_2 * predict_ib;
				curr0 = -(curr1 + curr2);
			}
		}
#endif
#endif
	}
#endif

	// =========================================================================
	// 步骤 21：将最终选定的电流值存入全局采样缓冲区（供外部读取）
	// =========================================================================
	// ADC_curr_norm_value[] 是经过采样策略优化后的最终三相电流值（安培），
	// 可被上层代码（如状态估算、故障检测）直接读取
	ADC_curr_norm_value[0 + norm_curr_ofs] = curr0;
	ADC_curr_norm_value[1 + norm_curr_ofs] = curr1;
	ADC_curr_norm_value[2 + norm_curr_ofs] = curr2;

	// =========================================================================
	// 步骤 22：将三相电流赋给局部变量 ia/ib/ic，便于后续 Clarke 变换使用
	// =========================================================================
	float ia = curr0;
	float ib = curr1;
	float ic = curr2;

	// =========================================================================
	// 步骤 23：母线电压低通滤波更新
	// =========================================================================
	// GET_INPUT_VOLTAGE() 读取当前 ADC 母线电压，系数 0.1 为一阶 IIR 滤波系数
	// （每拍以 10% 权重更新），过滤高频毛刺，保留稳态母线电压值
	UTILS_LP_FAST(motor_now->m_motor_state.v_bus, GET_INPUT_VOLTAGE(), 0.1);

	// =========================================================================
	// 步骤 24：读取编码器角度（仅当传感器已配置时）
	// =========================================================================
	volatile float enc_ang = 0;
	volatile bool encoder_is_being_used = false;

	if (virtual_motor_is_connected())
	{
		// 虚拟电机模式（测试/仿真）：从虚拟电机接口读取角度
		if (conf_now->foc_sensor_mode == FOC_SENSOR_MODE_ENCODER)
		{
			enc_ang = virtual_motor_get_angle_deg();
			encoder_is_being_used = true;
		}
	}
	else
	{
		// 真实编码器：调用 encoder_read_deg() 获取原始角度（度数）
		if (encoder_is_configured())
		{
			enc_ang = encoder_read_deg();
			encoder_is_being_used = true;
		}
	}

	if (encoder_is_being_used)
	{
		// =====================================================================
		// 步骤 25：编码器角度预处理（方向、速比、偏置、误差查表校正）
		// =====================================================================
		float phase_tmp = enc_ang;

		// 若编码器安装方向与电气角方向相反，则做镜像翻转
		if (conf_now->foc_encoder_inverted)
		{
			phase_tmp = 360.0 - phase_tmp;
		}

		// 乘以极对数比例：将机械角转换为电气角（多极对数电机）
		phase_tmp *= conf_now->foc_encoder_ratio;
		// 减去零点偏置：补偿编码器安装机械位置与电气零点的偏差
		phase_tmp -= conf_now->foc_encoder_offset;

		// 应用误差校正查表（若启用了 enc_corr_en）
		// enc_corr[360] 存储了每度的非线性误差补偿量（单位：度），
		// 用于补偿编码器制造误差、安装偏心等系统误差
		if (g_backup.enc_corr_en == 1)
		{
			utils_norm_angle((float *)(&enc_ang)); // Probably not needed
			int corr_ind = (int)enc_ang;
			utils_truncate_number_int(&corr_ind, 0, 359);
			phase_tmp -= (float)g_backup.enc_corr[corr_ind];
		}

		// 归一化到 [0°, 360°) 范围，再转换为弧度存入 m_phase_now_encoder
		utils_norm_angle((float *)&phase_tmp);
		motor_now->m_phase_now_encoder = DEG2RAD_f(phase_tmp);
	}

	if (motor_now->m_state == MC_STATE_RUNNING)
	{
		// =====================================================================
		// 步骤 26：Clarke 变换（三相静止坐标系 → α/β 两相静止坐标系）
		// =====================================================================
		// 幅值不变的 Clarke 变换公式（等幅值约定）：
		//   完整 3 相版本（full_clarke=true，测量了全部三相）：
		//     i_α = (2/3)*ia - (1/3)*ib - (1/3)*ic
		//     i_β = (1/√3)*ib - (1/√3)*ic
		//   简化 2 相版本（full_clarke=false，只有 ia、ib，ic 由 KCL 推算）：
		//     i_α = ia
		//     i_β = (1/√3)*ia + (2/√3)*ib
		// 两种公式在平衡三相条件下等价，但简化版依赖 ia+ib+ic=0 假设。
		if (full_clarke)
		{
			// Full Clarke Transform
			motor_now->m_motor_state.i_alpha = (2.0 / 3.0) * ia - (1.0 / 3.0) * ib - (1.0 / 3.0) * ic;
			motor_now->m_motor_state.i_beta = ONE_BY_SQRT3 * ib - ONE_BY_SQRT3 * ic;
		}
		else
		{
			// Clarke transform assuming balanced currents
			motor_now->m_motor_state.i_alpha = ia;
			motor_now->m_motor_state.i_beta = ONE_BY_SQRT3 * ia + TWO_BY_SQRT3 * ib;
		}

		// =====================================================================
		// 步骤 27：HFI 样本带偏置平均（减少高频注入对电流测量的影响）
		// =====================================================================
		// 保存本拍（带 HFI 注入偏置）的 α/β 电流，供 HFI 算法差分使用
		motor_now->m_i_alpha_sample_with_offset = motor_now->m_motor_state.i_alpha;
		motor_now->m_i_beta_sample_with_offset = motor_now->m_motor_state.i_beta;

		// 若上一拍已存入 HFI 无偏置样本（m_i_alpha_beta_has_offset=true），
		// 则将有偏置样本（本拍）与无偏置样本（上拍存入 sample_next）平均，
		// 消除 HFI 注入电压在 α/β 域引起的半周期直流偏置，获得更准确的基波电流
		if (motor_now->m_i_alpha_beta_has_offset)
		{
			motor_now->m_motor_state.i_alpha = 0.5 * (motor_now->m_motor_state.i_alpha + motor_now->m_i_alpha_sample_next);
			motor_now->m_motor_state.i_beta = 0.5 * (motor_now->m_motor_state.i_beta + motor_now->m_i_beta_sample_next);
			motor_now->m_i_alpha_beta_has_offset = false;
		}

		// =====================================================================
		// 步骤 28：读取常用状态变量快照（减少结构体解引用次数，提高效率）
		// =====================================================================
		const float duty_now = motor_now->m_motor_state.duty_now;
		const float duty_abs = fabsf(duty_now);
		const float vq_now = motor_now->m_motor_state.vq;	 // 上拍 q 轴电压（用于制动方向判断）
		const float speed_fast_now = motor_now->m_pll_speed; // 快速速度估算（rad/s）

		// 读取本拍 d/q 轴电流目标值（初始值，后续会根据控制模式调整）
		float id_set_tmp = motor_now->m_id_set;
		float iq_set_tmp = motor_now->m_iq_set;
		// 重置最大占空比到配置上限（后续 duty 控制模式可能会动态降低它）
		motor_now->m_motor_state.max_duty = conf_now->l_max_duty;

		// =====================================================================
		// 步骤 29：电流制动模式下，将 iq 目标值限制在最大再生制动电流范围内
		// =====================================================================
		// CONTROL_MODE_CURRENT_BRAKE：通过施加与转速方向相反的 q 轴电流来制动
		// lo_current_min 通常为负值（如 -60A），取其负数得到正的制动电流上限
		if (motor_now->m_control_mode == CONTROL_MODE_CURRENT_BRAKE)
		{
			utils_truncate_number_abs(&iq_set_tmp, -conf_now->lo_current_min);
		}

		// =====================================================================
		// 步骤 30：占空比绝对值和有符号占空比的低通滤波更新
		// =====================================================================
		// 系数 0.01 对应约 100 拍时间常数，使滤波后的占空比非常平滑，
		// 用于制动模式下的方向检测（避免噪声触发误判）
		UTILS_LP_FAST(motor_now->m_duty_abs_filtered, duty_abs, 0.01);
		utils_truncate_number_abs((float *)&motor_now->m_duty_abs_filtered, 1.0);

		UTILS_LP_FAST(motor_now->m_duty_filtered, duty_now, 0.01);
		utils_truncate_number_abs((float *)&motor_now->m_duty_filtered, 1.0);

		// =====================================================================
		// 步骤 31：判断是否进入占空比控制模式
		// =====================================================================
		// 以下三种控制模式都需要运行内部占空比 PI 控制器（而非直接使用外部 iq_set）：
		//   CONTROL_MODE_DUTY：直接给定占空比目标
		//   CONTROL_MODE_OPENLOOP_DUTY：开环电压模式 + 占空比限幅
		//   CONTROL_MODE_OPENLOOP_DUTY_PHASE：同上，但相位由外部给定
		float duty_set = motor_now->m_duty_cycle_set;
		bool control_duty = motor_now->m_control_mode == CONTROL_MODE_DUTY ||
							motor_now->m_control_mode == CONTROL_MODE_OPENLOOP_DUTY ||
							motor_now->m_control_mode == CONTROL_MODE_OPENLOOP_DUTY_PHASE;

		// =====================================================================
		// 步骤 32：CURRENT_BRAKE 模式下的零占空比制动逻辑（方向切换时短路三相）
		// =====================================================================
		// Short all phases (duty=0) the moment the direction or modulation changes sign. That will avoid
		// active braking or changing direction. Keep all phases shorted (duty == 0) until the
		// braking current reaches the set or maximum value, then go back to current control
		// mode. Stay in duty=0 for at least 10 cycles to avoid jumping in and out of that mode rapidly
		// around the threshold.
		// 当转速方向、q 轴电压方向切换，或电流尚未达到制动目标时，
		// 临时将所有相短路（duty=0），避免出现非预期的主动驱动或换向。
		if (motor_now->m_control_mode == CONTROL_MODE_CURRENT_BRAKE)
		{
			if ((SIGN(speed_fast_now) != SIGN(motor_now->m_br_speed_before) || // 转速符号变化
				 SIGN(vq_now) != SIGN(motor_now->m_br_vq_before) ||			   // vq 符号变化
				 fabsf(motor_now->m_duty_filtered) < 0.001 ||				   // 占空比接近零
				 motor_now->m_br_no_duty_samples < 10) &&					   // 短路持续计数不足 10 拍
				motor_now->m_motor_state.i_abs_filter < fabsf(iq_set_tmp))	   // 电流未达到目标值
			{
				// 进入零占空比短路制动模式，重置计数器
				control_duty = true;
				duty_set = 0.0;
				motor_now->m_br_no_duty_samples = 0;
			}
			else if (motor_now->m_br_no_duty_samples < 10)
			{
				// 计数器未满 10 拍，继续保持零占空比短路（避免频繁进出制动模式）
				control_duty = true;
				duty_set = 0.0;
				motor_now->m_br_no_duty_samples++;
			}
		}
		else
		{
			// 非制动模式：将计数器设为大值（100），使得制动模式退出条件立即满足
			motor_now->m_br_no_duty_samples = 100;
		}

		// 记录上一拍的速度符号和 vq 符号，用于下一拍的制动方向判断
		motor_now->m_br_speed_before = speed_fast_now;
		motor_now->m_br_vq_before = vq_now;

		// =====================================================================
		// 步骤 33：速度 PID 目标转速低于最小 ERPM 时切换为零占空比制动
		// =====================================================================
		// 防止在极低速或停止命令时电机持续运转（以 duty=0 短路替代速度 PID 控制）
		if (motor_now->m_control_mode == CONTROL_MODE_SPEED &&
			fabsf(motor_now->m_speed_pid_set_rpm) < conf_now->s_pid_min_erpm)
		{
			control_duty = true;
			duty_set = 0.0;
		}

		// =====================================================================
		// 步骤 34：从 duty 模式切换回电流模式时，预加载 vq 积分器
		// =====================================================================
		// 退出 duty 控制时，将 vq_int 设为当前实际 vq，
		// 避免积分器从零开始爬升时产生大电流尖峰（电流跳变抑制）
		// Reset integrator when leaving duty cycle mode, as the windup protection is not too fast. Making
		// better windup protection is probably better, but not easy.
		if (!control_duty && motor_now->m_was_control_duty)
		{
			motor_now->m_motor_state.vq_int = motor_now->m_motor_state.vq;
			// 若解耦类型含反电动势前馈，还需减去 BEMF 分量（与 control_current 中的处理对称）
			if (conf_now->foc_cc_decoupling == FOC_CC_DECOUPLING_BEMF ||
				conf_now->foc_cc_decoupling == FOC_CC_DECOUPLING_CROSS_BEMF)
			{
				motor_now->m_motor_state.vq_int -= motor_now->m_pll_speed * conf_now->foc_motor_flux_linkage;
			}
		}
		// 记录上一拍是否处于 duty 控制模式（用于下一拍的"离开"检测）
		motor_now->m_was_control_duty = control_duty;

		// 确定 duty 控制对应的最大电流（正常模式：lo_current_max；制动模式：|lo_current_min|）
		float current_max_for_duty = conf_now->lo_current_max;
		if (motor_now->m_control_mode == CONTROL_MODE_CURRENT_BRAKE)
		{
			current_max_for_duty = fabsf(conf_now->lo_current_min);
		}

		// =====================================================================
		// 步骤 35：非 duty 控制时重置 duty 积分项（m_duty_i_term）
		// =====================================================================
		// 将积分项设为当前 iq 的归一化值（而非 0），以便下次进入 duty 模式时软启动
		if (!control_duty)
		{
			motor_now->m_duty_i_term = motor_now->m_motor_state.iq / current_max_for_duty;
			motor_now->duty_was_pi = false;
		}

		if (control_duty)
		{
			// =====================================================================
			// 步骤 36：占空比 PI 控制器
			// =====================================================================
			// duty_set：目标占空比（来自外部命令）
			// duty_abs：当前实际占空比绝对值
			// 若当前占空比大于目标占空比 0.01 以上，需要降速，运行 PI 控制器，
			// 输出 iq_set_tmp 来控制电流（间接降低占空比）。
			// Duty cycle control
			if (fabsf(duty_set) < (duty_abs - 0.01) &&
				(!motor_now->duty_was_pi || SIGN(motor_now->duty_pi_duty_last) == SIGN(duty_now)))
			{
				// Truncating the duty cycle here would be dangerous, so run a PI controller.

				motor_now->duty_pi_duty_last = duty_now;
				motor_now->duty_was_pi = true;

				// 正占空比时若积分项为正（加速趋势），立即归零防止过冲
				// 负占空比时若积分项为负，同样归零。
				// 制动模式下保持积分项（避免制动不连续）。
				// Reset the integrator in duty mode to not increase the duty if the load suddenly changes. In braking
				// mode this would cause a discontinuity, so there we want to keep the value of the integrator.
				if (motor_now->m_control_mode == CONTROL_MODE_DUTY)
				{
					if (duty_now > 0.0)
					{
						if (motor_now->m_duty_i_term > 0.0)
						{
							motor_now->m_duty_i_term = 0.0;
						}
					}
					else
					{
						if (motor_now->m_duty_i_term < 0.0)
						{
							motor_now->m_duty_i_term = 0.0;
						}
					}
				}

				// 计算占空比误差：目标占空比 - 实际占空比
				float error = duty_set - motor_now->m_motor_state.duty_now;

				// 归一化系数：将误差单位从占空比转换为电流（1/V_bus）
				float scale = 1.0 / motor_now->m_motor_state.v_bus;
				// 比例项：foc_duty_dowmramp_kp 为占空比 PI 的 Kp 参数
				float p_term = error * conf_now->foc_duty_dowmramp_kp * scale;
				// 积分项累加：foc_duty_dowmramp_ki 为 Ki 参数，dt 为时间步长
				motor_now->m_duty_i_term += error * (conf_now->foc_duty_dowmramp_ki * dt) * scale;

				// 积分项防饱和（windup 保护），限制在 [-1, 1]
				// I-term wind-up protection
				utils_truncate_number((float *)&motor_now->m_duty_i_term, -1.0, 1.0);

				// PI 输出限制在 [-1, 1] 后映射为电流目标（乘以允许的最大电流）
				float output = p_term + motor_now->m_duty_i_term;
				utils_truncate_number(&output, -1.0, 1.0);
				iq_set_tmp = output * current_max_for_duty;
			}
			else
			{
				// =====================================================================
				// 步骤 37：当前占空比 ≤ 目标占空比时，直接限制最大调制并施加最大电流
				// =====================================================================
				// 不再需要 PI 降速，直接设置 max_duty = duty_set（限制调制上限），
				// 并以满电流加速（正方向）或制动（负方向）
				motor_now->m_duty_i_term = motor_now->m_motor_state.iq / current_max_for_duty;
				motor_now->m_motor_state.max_duty = duty_set;
				if (duty_set > 0.0)
				{
					iq_set_tmp = current_max_for_duty;
				}
				else
				{
					iq_set_tmp = -current_max_for_duty;
				}
				motor_now->duty_was_pi = false;
			}
		}
		else if (motor_now->m_control_mode == CONTROL_MODE_CURRENT_BRAKE)
		{
			// =====================================================================
			// 步骤 38：电流制动模式下，根据转速符号翻转 iq_set 方向
			// =====================================================================
			// 制动时 q 轴目标电流应始终与转速方向相反（产生制动转矩）
			// SIGN(speed_fast_now)：转速方向符号（+1 或 -1）
			// Braking
			iq_set_tmp = -SIGN(speed_fast_now) * fabsf(iq_set_tmp);
		}

		// =====================================================================
		// 步骤 39：设置电机相位角（融合观测器 + 传感器）
		// =====================================================================
		{
			if (!motor_now->m_phase_override)
			{
				// -----------------------------------------------------------------
				// 步骤 39a：运行无传感器磁通量观测器（Luenberger 型）
				// -----------------------------------------------------------------
				// foc_observer_update 使用上一拍输出的 v_alpha/v_beta 和本拍测量的
				// i_alpha/i_beta，更新内部状态 x1/x2（反电动势积分量），
				// 并输出观测到的转子磁链角度 m_phase_now_observer（弧度）
				foc_observer_update(motor_now->m_motor_state.v_alpha, motor_now->m_motor_state.v_beta,
									motor_now->m_motor_state.i_alpha, motor_now->m_motor_state.i_beta,
									dt, &(motor_now->m_observer_state), &motor_now->m_phase_now_observer, motor_now);

				// -----------------------------------------------------------------
				// 步骤 39b：观测器相位超前补偿
				// -----------------------------------------------------------------
				// 由于 PWM 开关延迟和电流采样延迟，观测器输出相位会滞后于真实转子相位。
				// 补偿量 = 转速(rad/s) × dt × (0.5 + foc_observer_offset)
				//   其中 0.5 对应半个开关周期的固有延迟
				//   foc_observer_offset 为用户可调节的附加超前量
				// Compensate from the phase lag caused by the switching frequency. This is important for motors
				// that run on high ERPM compared to the switching frequency.
				motor_now->m_phase_now_observer += motor_now->m_pll_speed * dt * (0.5 + conf_now->foc_observer_offset);
				utils_norm_angle_rad((float *)&motor_now->m_phase_now_observer);
			}

			// -----------------------------------------------------------------
			// 步骤 39c：根据传感器模式选择最终使用的相位角
			// -----------------------------------------------------------------
			switch (conf_now->foc_sensor_mode)
			{
			case FOC_SENSOR_MODE_ENCODER:
				// 编码器模式：融合观测器角度和编码器角度
				// foc_correct_encoder 在低速时更相信编码器，高速时更相信观测器
				// （切换速度由 foc_sl_erpm 参数控制）
				if (encoder_index_found() || virtual_motor_is_connected())
				{
					motor_now->m_motor_state.phase = foc_correct_encoder(
						motor_now->m_phase_now_observer,
						motor_now->m_phase_now_encoder,
						motor_now->m_speed_est_fast,
						conf_now->foc_sl_erpm,
						motor_now);
				}
				else
				{
					// 编码器索引脉冲尚未找到，使用无索引估算角度（开环旋转）
					motor_now->m_motor_state.phase = motor_now->m_phase_now_encoder_no_index;
				}

				// 编码器模式下 id 目标始终为 0（无需额外励磁，编码器已提供精确相位）
				if (!motor_now->m_phase_override && motor_now->m_control_mode != CONTROL_MODE_OPENLOOP_PHASE)
				{
					id_set_tmp = 0.0;
				}
				break;

			case FOC_SENSOR_MODE_HALL:
				// 霍尔传感器模式：融合观测器角度和霍尔六步换相角度
				// foc_correct_hall 综合转速和霍尔状态，平滑地跟踪转子相位
				motor_now->m_motor_state.phase = foc_correct_hall(motor_now->m_phase_now_observer, dt, motor_now,
																  utils_read_hall(motor_now != &m_motor_1, conf_now->m_hall_extra_samples));

				if (!motor_now->m_phase_override && motor_now->m_control_mode != CONTROL_MODE_OPENLOOP_PHASE)
				{
					id_set_tmp = 0.0;
				}
				break;

			case FOC_SENSOR_MODE_SENSORLESS:
				// 纯无传感器模式：直接使用观测器角度
				if (motor_now->m_phase_observer_override)
				{
					// 外部相位强制模式（如开环起动辅助）：使用强制角度和状态
					motor_now->m_motor_state.phase = motor_now->m_phase_now_observer_override;
					motor_now->m_observer_state.x1 = motor_now->m_observer_x1_override;
					motor_now->m_observer_state.x2 = motor_now->m_observer_x2_override;
					// 添加开环加速辅助 q 轴电流增量（避免低速起步失速）
					iq_set_tmp += conf_now->foc_sl_openloop_boost_q * SIGN(iq_set_tmp);
					if (conf_now->foc_sl_openloop_max_q > conf_now->cc_min_current)
					{
						utils_truncate_number_abs(&iq_set_tmp, conf_now->foc_sl_openloop_max_q);
					}
				}
				else
				{
					motor_now->m_motor_state.phase = motor_now->m_phase_now_observer;
				}

				if (!motor_now->m_phase_override && motor_now->m_control_mode != CONTROL_MODE_OPENLOOP_PHASE)
				{
					id_set_tmp = 0.0;
				}
				break;

			case FOC_SENSOR_MODE_HFI_START:
				// HFI 起始模式：使用无传感器观测器角度做初始跟踪，
				// 待 HFI 估算完成后再切换到 HFI 模式
				motor_now->m_motor_state.phase = motor_now->m_phase_now_observer;

				if (motor_now->m_phase_observer_override)
				{
					// 外部强制相位激活时重置 HFI 状态，准备重新估算极性
					motor_now->m_hfi.est_done_cnt = 0;
					motor_now->m_hfi.flip_cnt = 0;

					motor_now->m_min_rpm_hyst_timer = 0.0;
					motor_now->m_min_rpm_timer = 0.0;
					motor_now->m_phase_observer_override = false;

					motor_now->m_motor_state.id_target = 0.0;
					motor_now->m_motor_state.id_override_hfi = false;
				}

				if (!motor_now->m_phase_override && motor_now->m_control_mode != CONTROL_MODE_OPENLOOP_PHASE)
				{
					id_set_tmp = 0.0;
				}
				break;

			case FOC_SENSOR_MODE_HFI:
			case FOC_SENSOR_MODE_HFI_V2:
			case FOC_SENSOR_MODE_HFI_V3:
			case FOC_SENSOR_MODE_HFI_V4:
			case FOC_SENSOR_MODE_HFI_V5:
				// -----------------------------------------------------------------
				// HFI 高频注入传感器模式
				// -----------------------------------------------------------------
				// 当转速超过 foc_sl_erpm_hfi 时，使用无传感器观测器
				// 当转速低于 foc_sl_erpm_hfi 时，累计 observer_zero_time，
				// 超过 foc_hfi_obs_ovr_sec 秒后将观测器角度同步到 HFI 角度
				if (fabsf(RADPS2RPM_f(motor_now->m_speed_est_fast)) > conf_now->foc_sl_erpm_hfi)
				{
					// 高速时：观测器有效，清零 HFI 观测器无效时间计数
					motor_now->m_hfi.observer_zero_time = 0;
				}
				else
				{
					// 低速时：累计观测器无效时间（低速时 BEMF 太小，观测器不可信）
					motor_now->m_hfi.observer_zero_time += dt;
				}

				if (motor_now->m_hfi.observer_zero_time < conf_now->foc_hfi_obs_ovr_sec)
				{
					// 观测器有效期内：用观测器角度覆盖 HFI 角度（确保过渡平滑）
					motor_now->m_hfi.angle = motor_now->m_phase_now_observer;
					motor_now->m_hfi.double_integrator = -motor_now->m_speed_est_fast;
				}

				// foc_correct_encoder 在此用于低速 HFI / 高速观测器之间的融合（同编码器融合机制）
				motor_now->m_motor_state.phase = foc_correct_encoder(
					motor_now->m_phase_now_observer,
					motor_now->m_hfi.angle,
					motor_now->m_speed_est_fast,
					conf_now->foc_sl_erpm_hfi,
					motor_now);

				if (!motor_now->m_phase_override && motor_now->m_control_mode != CONTROL_MODE_OPENLOOP_PHASE)
				{
					id_set_tmp = 0.0;
				}
				break;
			}

			// -----------------------------------------------------------------
			// 步骤 39d：特殊控制模式下的相位强制覆盖
			// -----------------------------------------------------------------
			if (motor_now->m_control_mode == CONTROL_MODE_HANDBRAKE)
			{
				// 手刹模式：将相位强制为 0，q 轴电流在 d=0 方向产生锁定转矩
				// Force the phase to 0 in handbrake mode so that the current simply locks the rotor.
				motor_now->m_motor_state.phase = 0.0;
			}
			else if (motor_now->m_control_mode == CONTROL_MODE_OPENLOOP ||
					 motor_now->m_control_mode == CONTROL_MODE_OPENLOOP_DUTY)
			{
				// 开环电流/占空比模式：以指定角速度（m_openloop_speed）旋转相位（开环积分）
				motor_now->m_openloop_angle += dt * motor_now->m_openloop_speed;
				utils_norm_angle_rad((float *)&motor_now->m_openloop_angle);
				motor_now->m_motor_state.phase = motor_now->m_openloop_angle;
			}
			else if (motor_now->m_control_mode == CONTROL_MODE_OPENLOOP_PHASE ||
					 motor_now->m_control_mode == CONTROL_MODE_OPENLOOP_DUTY_PHASE)
			{
				// 开环相位直接给定模式：相位由外部直接设置的 m_openloop_phase 决定
				motor_now->m_motor_state.phase = motor_now->m_openloop_phase;
			}

			// 外部硬性相位覆盖（调试/测试用）：m_phase_override=true 时忽略所有估算
			if (motor_now->m_phase_override)
			{
				motor_now->m_motor_state.phase = motor_now->m_phase_now_override;
			}

			// -----------------------------------------------------------------
			// 步骤 39e：根据最终相位角计算 sin/cos（用于 Park 变换）
			// -----------------------------------------------------------------
			// utils_fast_sincos_better 使用查表+线性插值，精度和速度均衡
			utils_fast_sincos_better(motor_now->m_motor_state.phase,
									 (float *)&motor_now->m_motor_state.phase_sin,
									 (float *)&motor_now->m_motor_state.phase_cos);
		}

		// =====================================================================
		// 步骤 40：MTPA（最大转矩每安策略）计算 id/iq 最优分配
		// =====================================================================
		// 对于凸极电机（Ld ≠ Lq），适当注入 d 轴磁化电流可提高单位电流转矩。
		// MTPA 最优化条件（忽略磁饱和）：
		//   id = [λ - √(λ² + 8*(Ld-Lq)²*iq²)] / (4*(Ld-Lq))
		//   其中 λ = foc_motor_flux_linkage（永磁磁链）
		// 见: https://github.com/vedderb/bldc/pull/179
		const float ld_lq_diff = conf_now->foc_motor_ld_lq_diff;
		if (conf_now->foc_mtpa_mode != MTPA_MODE_OFF && ld_lq_diff != 0.0 &&
			motor_now->m_control_mode != CONTROL_MODE_OPENLOOP_PHASE)
		{
			const float lambda = conf_now->foc_motor_flux_linkage;

			float iq_ref = iq_set_tmp;
			if (conf_now->foc_mtpa_mode == MTPA_MODE_IQ_MEASURED)
			{
				// 使用滤波后的实测 iq（而非设定值）来计算 MTPA，
				// 避免在目标快速变化时 id 波动过大
				iq_ref = utils_min_abs(iq_set_tmp, motor_now->m_motor_state.iq_filter);
			}

			// 按 MTPA 公式更新 id_set_tmp（产生额外磁化电流）
			id_set_tmp = (lambda - sqrtf(SQ(lambda) + 8.0 * SQ(ld_lq_diff * iq_ref))) / (4.0 * ld_lq_diff);
			// 保持总电流矢量幅值不变（iq² + id² = 常数），调整 iq 以补偿新增的 id
			iq_set_tmp = SIGN(iq_set_tmp) * sqrtf(SQ(iq_set_tmp) - SQ(id_set_tmp));
		}

		// =====================================================================
		// 步骤 41：叠加弱磁（Field Weakening）电流
		// =====================================================================
		// m_i_fw_set 由 1kHz 的 timer_update → foc_run_fw 计算（见 timer_update 注释）
		// 弱磁电流以负 d 轴方向注入，降低定子磁通，使电机在母线电压不足时继续提速
		const float mod_q = motor_now->m_motor_state.mod_q_filter;

		// Running FW from the 1 khz timer seems fast enough.
		//		run_fw(motor_now, dt);
		id_set_tmp -= motor_now->m_i_fw_set;
		// q 轴弱磁损失补偿：弱磁时 q 轴也会产生额外电流分量
		// foc_fw_q_current_factor 为 q 轴弱磁因子（通常小于 1）
		iq_set_tmp -= SIGN(mod_q) * motor_now->m_i_fw_set * conf_now->foc_fw_q_current_factor;

		// =====================================================================
		// 步骤 42：三级电流限幅（输入电流 → 电机电流 → 合矢量幅值）
		// =====================================================================
		// Apply current limits
		// TODO: Consider D axis current for the input current as well. Currently this is done using
		// l_in_current_map_start in update_override_limits.
		// 第一级：输入电流限制（由母线侧电流上限 lo_in_current 推算 iq 上限）
		// 注：输入电流 ≈ mod_q * iq（q 轴功率分量）
		if (mod_q > 0.001)
		{
			utils_truncate_number(&iq_set_tmp, conf_now->lo_in_current_min / mod_q, conf_now->lo_in_current_max / mod_q);
		}
		else if (mod_q < -0.001)
		{
			utils_truncate_number(&iq_set_tmp, conf_now->lo_in_current_max / mod_q, conf_now->lo_in_current_min / mod_q);
		}

		// 第二级：电机输出电流上下限（lo_current_max / lo_current_min）
		// 根据调制量符号区分电动/发电方向
		if (mod_q > 0.0)
		{
			utils_truncate_number(&iq_set_tmp, conf_now->lo_current_min, conf_now->lo_current_max);
		}
		else
		{
			utils_truncate_number(&iq_set_tmp, -conf_now->lo_current_max, -conf_now->lo_current_min);
		}

		// 第三级：d/q 合矢量幅值限制（|id|² + |iq|² ≤ current_max²）
		// 优先保证 id（d 轴磁化电流），在剩余幅值范围内限制 iq
		float current_max_abs = fabsf(utils_max_abs(conf_now->lo_current_max, conf_now->lo_current_min));
		utils_truncate_number_abs(&id_set_tmp, current_max_abs);
		utils_truncate_number_abs(&iq_set_tmp, sqrtf(SQ(current_max_abs) - SQ(id_set_tmp)));

		// =====================================================================
		// 步骤 43：将最终目标电流写入电机状态，调用底层电流控制器
		// =====================================================================
		// id_override_hfi：HFI 算法可能临时接管 id_target，此时外部不覆盖
		if (!motor_now->m_motor_state.id_override_hfi)
		{
			motor_now->m_motor_state.id_target = id_set_tmp;
		}
		motor_now->m_motor_state.iq_target = iq_set_tmp;

		// 调用 Park 变换 + PI 控制器 + SVM 输出，完成本拍电流控制
		// 这是 FOC 控制链路的最后一步，输出写入定时器 CCR 寄存器
		control_current(motor_now, dt);
	}
	else
	{
		// =====================================================================
		// 步骤 44：电机未运行（MC_STATE_OFF）时的状态维护
		// =====================================================================
		// 电机处于停止/故障/空闲状态，不输出驱动电流。
		// 但仍需维护观测器和滤波器状态，以便电机重新启动时能平滑切换。

		// 当电机未被驱动时，所有电流状态清零
		// The current is 0 when the motor is undriven
		motor_now->m_motor_state.i_alpha = 0.0;
		motor_now->m_motor_state.i_beta = 0.0;
		motor_now->m_motor_state.id = 0.0;
		motor_now->m_motor_state.iq = 0.0;
		motor_now->m_motor_state.id_filter = 0.0;
		motor_now->m_motor_state.iq_filter = 0.0;
		motor_now->m_duty_i_term = 0.0;
#ifdef HW_HAS_INPUT_CURRENT_SENSOR
		// 更新输入电流偏置（仅在未驱动时采集，此时输入电流应为零）
		GET_INPUT_CURRENT_OFFSET(); // TODO: should this be done here?
#endif
		motor_now->m_motor_state.i_bus = 0.0;
		motor_now->m_motor_state.i_abs = 0.0;
		motor_now->m_motor_state.i_abs_filter = 0.0;

		// =====================================================================
		// 步骤 45：跟踪反电动势（在不驱动时保持 v_alpha/v_beta 同步）
		// =====================================================================
		// update_valpha_vbeta(motor_now, 0.0, 0.0)：以零调制量计算当前实际
		// 作用于定子的电压（考虑死区补偿），使观测器能正确估算 BEMF
		// Track back emf
		update_valpha_vbeta(motor_now, 0.0, 0.0);

		// =====================================================================
		// 步骤 46：无驱动时运行磁通量观测器（维持相位角跟踪）
		// =====================================================================
		// 即使电机不被驱动，观测器也必须持续运行：
		//   1. 避免重新启动时相位估算从零开始（导致电流冲击）
		//   2. 为 HFI 提供基准角度
		// 注意：此处 phase 输出指针传 0（仅更新内部状态，不写入 m_phase_now_observer）
		// 相位角后续用 atan2(x2_prev+x2, x1_prev+x1) 的滤波方式计算
		// Run observer
		foc_observer_update(motor_now->m_motor_state.v_alpha, motor_now->m_motor_state.v_beta,
							motor_now->m_motor_state.i_alpha, motor_now->m_motor_state.i_beta,
							dt, &(motor_now->m_observer_state), 0, motor_now);

		// 用上一拍（prev）和本拍观测器输出的加权平均角度，减少 atan2 噪声
		motor_now->m_phase_now_observer = utils_fast_atan2(motor_now->m_x2_prev + motor_now->m_observer_state.x2,
														   motor_now->m_x1_prev + motor_now->m_observer_state.x1);

		// =====================================================================
		// 步骤 47：观测器相位超前补偿（仅偏置部分，无 0.5 倍修正）
		// =====================================================================
		// 与运行状态（步骤 39b）的补偿量相比，少了 0.5 因子，
		// 原因：未驱动时切换延迟不同，偏置量需要对称以避免重新驱动时相位突变。
		// The observer phase offset has to be added here as well, with 0.5 switching cycles offset
		// compared to when running. Otherwise going from undriven to driven causes a current
		// spike.
		motor_now->m_phase_now_observer += motor_now->m_pll_speed * dt * conf_now->foc_observer_offset;
		utils_norm_angle_rad((float *)&motor_now->m_phase_now_observer);

		// 保存本拍观测器 x1/x2 状态，用于下一拍加权平均（减少单拍噪声影响）
		motor_now->m_x1_prev = motor_now->m_observer_state.x1;
		motor_now->m_x2_prev = motor_now->m_observer_state.x2;

		// =====================================================================
		// 步骤 48：未驱动时的相位角选择（与运行状态相同的传感器融合逻辑）
		// =====================================================================
		{
			switch (conf_now->foc_sensor_mode)
			{
			case FOC_SENSOR_MODE_ENCODER:
				// 编码器融合：foc_correct_encoder 在低速信任编码器，高速信任观测器
				motor_now->m_motor_state.phase = foc_correct_encoder(
					motor_now->m_phase_now_observer,
					motor_now->m_phase_now_encoder,
					motor_now->m_speed_est_fast,
					conf_now->foc_sl_erpm,
					motor_now);
				break;
			case FOC_SENSOR_MODE_HALL:
				// 霍尔传感器融合
				motor_now->m_motor_state.phase = foc_correct_hall(motor_now->m_phase_now_observer, dt, motor_now,
																  utils_read_hall(motor_now != &m_motor_1, conf_now->m_hall_extra_samples));
				break;
			case FOC_SENSOR_MODE_SENSORLESS:
				// 纯无传感器模式：直接使用观测器角度
				motor_now->m_motor_state.phase = motor_now->m_phase_now_observer;
				break;
			case FOC_SENSOR_MODE_HFI:
			case FOC_SENSOR_MODE_HFI_V2:
			case FOC_SENSOR_MODE_HFI_V3:
			case FOC_SENSOR_MODE_HFI_V4:
			case FOC_SENSOR_MODE_HFI_V5:
			case FOC_SENSOR_MODE_HFI_START:
			{
				// HFI 各模式：停止时使用观测器角度，并在低速时重置 HFI 状态
				motor_now->m_motor_state.phase = motor_now->m_phase_now_observer;

				// The Single and double pulse modes do not appear to work well when the motor
				// already is spinning. Therefore use the openloop ERPM value for now, as it
				// is a much lower value by default. TODO: This is a hack, look into this properly!
				// HFI 六矢量模式（SIX_VECTOR）使用略高的速度阈值（foc_sl_erpm_hfi * 1.1），
				// 其余使用 foc_openloop_rpm 作为重置速度阈值
				float rpm_tres = conf_now->foc_hfi_amb_mode == FOC_AMB_MODE_SIX_VECTOR ? (conf_now->foc_sl_erpm_hfi * 1.1) : conf_now->foc_openloop_rpm;

				if (fabsf(RADPS2RPM_f(motor_now->m_pll_speed)) < rpm_tres)
				{
					// 电机已经停止（或极低速），重置 HFI 估算计数器和极性翻转计数器
					motor_now->m_hfi.est_done_cnt = 0;
					motor_now->m_hfi.flip_cnt = 0;
				}
			}
			break;
			}

			// 根据最终相位角更新 sin/cos（供 Park 变换使用）
			utils_fast_sincos_better(motor_now->m_motor_state.phase,
									 (float *)&motor_now->m_motor_state.phase_sin,
									 (float *)&motor_now->m_motor_state.phase_cos);
		}

		// =====================================================================
		// 步骤 49：恢复 HFI 电流滤波器并重置 HFI 状态
		// =====================================================================
		// 运行时 HFI 需要禁用电流滤波器以采集高频信号，
		// 停止时恢复滤波器正常工作（CURRENT_FILTER_ON）
		// HFI Restore
#ifdef HW_HAS_DUAL_MOTORS
		if (is_second_motor)
		{
			CURRENT_FILTER_ON_M2();
		}
		else
		{
			CURRENT_FILTER_ON();
		}
#else
		CURRENT_FILTER_ON();
#endif

		// 重置所有 HFI 内部状态为初始值（下次启动时从干净状态开始）
		motor_now->m_hfi.ind = 0;								 // 注入序列索引
		motor_now->m_hfi.ready = false;							 // HFI 估算完成标志
		motor_now->m_hfi.double_integrator = 0.0;				 // 双积分器（V2/V3 算法）
		motor_now->m_hfi.is_samp_n = false;						 // 样本极性标志
		motor_now->m_hfi.prev_sample = 0.0;						 // 上一样本值（q 轴）
		motor_now->m_hfi.prev_sample_d = 0.0;					 // 上一样本值（d 轴）
		motor_now->m_motor_state.id_target = 0.0;				 // 清零 id 目标
		motor_now->m_motor_state.id_override_hfi = false;		 // 解除 HFI id 控制权
		motor_now->m_hfi.angle = motor_now->m_motor_state.phase; // 同步 HFI 角度到当前相位

		// =====================================================================
		// 步骤 50：Park 变换 vd/vq（用于停止时积分器预加载）
		// =====================================================================
		// 即使不驱动，仍然估算当前作用电压的 d/q 分量，
		// 使得重新驱动时 PI 积分器能从 BEMF 处开始，避免电流尖峰
		float s = motor_now->m_motor_state.phase_sin;
		float c = motor_now->m_motor_state.phase_cos;

		// Park transform
		float vd_tmp = c * motor_now->m_motor_state.v_alpha + s * motor_now->m_motor_state.v_beta;
		float vq_tmp = c * motor_now->m_motor_state.v_beta - s * motor_now->m_motor_state.v_alpha;

		// 清除 NaN 值（防止初始状态异常传播）
		UTILS_NAN_ZERO(motor_now->m_motor_state.vd);
		UTILS_NAN_ZERO(motor_now->m_motor_state.vq);

		// 低通滤波更新 vd/vq（系数 0.2 为较快的滤波，使停止时跟踪 BEMF 变化）
		UTILS_LP_FAST(motor_now->m_motor_state.vd, vd_tmp, 0.2);
		UTILS_LP_FAST(motor_now->m_motor_state.vq, vq_tmp, 0.2);

		// =====================================================================
		// 步骤 51：将 BEMF 电压预加载到电流控制器积分器
		// =====================================================================
		// 这是防止重新驱动时电流尖峰的关键步骤：
		// 将 vd_int / vq_int 设为当前估算的 BEMF 电压，
		// 使得下一拍控制器从正确的工作点开始，无需经过积分器爬升阶段。
		// Set the current controller integrator to the BEMF voltage to avoid
		// a current spike when the motor is driven again. Notice that we have
		// to take decoupling into account.
		motor_now->m_motor_state.vd_int = motor_now->m_motor_state.vd;
		motor_now->m_motor_state.vq_int = motor_now->m_motor_state.vq;

		// =====================================================================
		// 步骤 52：BEMF 解耦补偿（vq_int 减去反电动势分量）
		// =====================================================================
		// 若电流控制器使用 BEMF 前馈解耦（FOC_CC_DECOUPLING_BEMF 或 CROSS_BEMF），
		// 则 vq_int 需要减去反电动势项 ω * λ（转速 × 永磁磁链），
		// 使得重新驱动时 q 轴 PI 积分器从 BEMF 叠加后的正确起点开始。
		if (conf_now->foc_cc_decoupling == FOC_CC_DECOUPLING_BEMF ||
			conf_now->foc_cc_decoupling == FOC_CC_DECOUPLING_CROSS_BEMF)
		{
			motor_now->m_motor_state.vq_int -= motor_now->m_pll_speed * conf_now->foc_motor_flux_linkage;
		}

		// =====================================================================
		// 步骤 53：将 vd/vq 归一化为调制指数 mod_d/mod_q
		// =====================================================================
		// 调制指数定义：mod = v / (2/3 * V_bus)（等幅值约定，峰值为 1）
		// voltage_normalize = 1 / (2/3 * V_bus) = 1.5 / V_bus
		// Update corresponding modulation
		/* voltage_normalize = 1/(2/3*V_bus) */
		const float voltage_normalize = 1.5 / motor_now->m_motor_state.v_bus;

		motor_now->m_motor_state.mod_d = motor_now->m_motor_state.vd * voltage_normalize;
		motor_now->m_motor_state.mod_q = motor_now->m_motor_state.vq * voltage_normalize;
		// mod_q_filter 为 mod_q 的低通滤波版本，用于电流限幅和方向判断（防噪声突变）
		UTILS_NAN_ZERO(motor_now->m_motor_state.mod_q_filter);
		UTILS_LP_FAST(motor_now->m_motor_state.mod_q_filter, motor_now->m_motor_state.mod_q, 0.2);
		utils_truncate_number_abs((float *)&motor_now->m_motor_state.mod_q_filter, 1.0);
	}

	// =========================================================================
	// 步骤 54：计算当前占空比（duty_now）
	// =========================================================================
	// duty_now = SIGN(vq) * √(mod_d² + mod_q²) * p_duty_norm
	// 其中 p_duty_norm = TWO_BY_SQRT3 / foc_overmod_factor
	// 与正弦调制最大值（1/TWO_BY_SQRT3）对应时 duty≈1，
	// 过调制时可突破 1（三角波注入使六步换相极限可达 duty=1.155）
	motor_now->m_motor_state.duty_now = SIGN(motor_now->m_motor_state.vq) *
										NORM2_f(motor_now->m_motor_state.mod_d, motor_now->m_motor_state.mod_q) *
										motor_now->p_duty_norm; // p_duty_norm = TWO_BY_SQRT3 / conf_now->foc_overmod_factor;

	// =========================================================================
	// 步骤 55：选择速度估算使用的相位源
	// =========================================================================
	// FOC_SPEED_SRC_CORRECTED：使用融合传感器后的相位（精度更高，含延迟补偿）
	// FOC_SPEED_SRC_OBSERVER：直接使用观测器原始角度
	float phase_for_speed_est = 0.0;
	switch (conf_now->foc_speed_soure)
	{
	case FOC_SPEED_SRC_CORRECTED:
		phase_for_speed_est = motor_now->m_motor_state.phase;
		break;
	case FOC_SPEED_SRC_OBSERVER:
		phase_for_speed_est = motor_now->m_phase_now_observer;
		break;
	};

	// =========================================================================
	// 步骤 56：运行 PLL 速度估算器（主速度）
	// =========================================================================
	// foc_pll_run 使用相位差的一阶 PLL 跟踪转速，输出 m_pll_speed（rad/s）和 m_pll_phase
	// PLL 带宽由参数 foc_pll_kp/foc_pll_ki 决定
	// Run PLL for speed estimation
	foc_pll_run(phase_for_speed_est, dt, &motor_now->m_pll_phase, &motor_now->m_pll_speed, conf_now);

	// =========================================================================
	// 步骤 57：低延迟快速速度估算（用于 HFI 和速度 PID）
	// =========================================================================
	// 直接对相位差微分，具有一个控制周期的延迟，但响应更快
	{
		// 计算本拍相位与上拍（m_phase_before_speed_est）之间的角度差
		// utils_angle_difference_rad 返回值限制在 (-π, π]
		float diff = utils_angle_difference_rad(phase_for_speed_est, motor_now->m_phase_before_speed_est);
		// 限制每拍差值在 ±60° 以内（防止相位跳变导致速度估算尖峰）
		utils_truncate_number(&diff, -M_PI / 3.0, M_PI / 3.0);

		// IIR 低通滤波：系数 0.01 = 约 100 拍时间常数（较慢，用于 speed_est_fast）
		UTILS_LP_FAST(motor_now->m_speed_est_fast, diff / dt, 0.01);
		UTILS_NAN_ZERO(motor_now->m_speed_est_fast);

		// IIR 低通滤波：系数 0.2 = 约 5 拍时间常数（较快，用于 speed_est_faster）
		UTILS_LP_FAST(motor_now->m_speed_est_faster, diff / dt, 0.2);
		UTILS_NAN_ZERO(motor_now->m_speed_est_faster);

		// 修正相位（融合传感器后）的速度估算（与 speed_est_fast 平行计算但用 phase 而非 observer）
		float diff_corr = utils_angle_difference_rad(motor_now->m_motor_state.phase, motor_now->m_phase_before_speed_est_corrected);
		utils_truncate_number(&diff_corr, -M_PI / 3.0, M_PI / 3.0);

		UTILS_LP_FAST(motor_now->m_speed_est_fast_corrected, diff_corr / dt, 0.01);
		UTILS_NAN_ZERO(motor_now->m_speed_est_fast_corrected);

		// PLL 防止超速（antiwindup）：限制 PLL 速度不超过快速估算速度的 3 倍
		// pll wind-up protection
		utils_truncate_number_abs((float *)&motor_now->m_pll_speed, fabsf(motor_now->m_speed_est_fast) * 3.0);

		// 更新上一拍相位记录
		motor_now->m_phase_before_speed_est = phase_for_speed_est;
		motor_now->m_phase_before_speed_est_corrected = motor_now->m_motor_state.phase;
	}

	// =========================================================================
	// 步骤 58：转速计更新（分辨率 = 60°，与 BLDC 模式相同）
	// =========================================================================
	// 将相位角划分为 6 个 60° 扇区（0-5），每跨越一个扇区计一个脉冲
	float ph_tmp = motor_now->m_motor_state.phase;
	utils_norm_angle_rad(&ph_tmp);
	// step = floor((phase + π) / (2π) * 6)，将 [0, 2π) 映射到扇区 [0, 5]
	int step = (int)floorf((ph_tmp + M_PI) / (2.0 * M_PI) * 6.0);
	utils_truncate_number_int(&step, 0, 5);
	int diff = step - motor_now->m_tacho_step_last;
	motor_now->m_tacho_step_last = step;

	// 处理扇区序号环绕（+6 或 -6 的跳变对应转过一整圈方向）
	if (diff > 3)
	{
		diff -= 6;
	}
	else if (diff < -2)
	{
		diff += 6;
	}

	// m_tachometer：有方向的转速脉冲计数（累加，正方向+、负方向-）
	// m_tachometer_abs：无方向的转速脉冲总计数（绝对值累加）
	motor_now->m_tachometer += diff;
	motor_now->m_tachometer_abs += abs(diff);

	// =========================================================================
	// 步骤 59：位置控制角度跟踪（用于位置 PID 控制器）
	// =========================================================================
	float angle_now = 0.0;
	if (encoder_is_configured())
	{
		if (conf_now->m_sensor_port_mode == SENSOR_PORT_MODE_TS5700N8501_MULTITURN)
		{
			// 多圈绝对值编码器（TS5700N8501）：读取多圈累计角度（度数）
			angle_now = encoder_read_deg_multiturn();
		}
		else
		{
			// 单圈编码器：使用本拍已读取的 enc_ang
			angle_now = enc_ang;
		}
	}
	else
	{
		// 无编码器：用观测器电气角（转换为度数）作为位置反馈
		angle_now = RAD2DEG_f(motor_now->m_motor_state.phase);
	}

	// 归一化到 [0°, 360°)
	utils_norm_angle(&angle_now);

	if (conf_now->p_pid_ang_div > 0.98 && conf_now->p_pid_ang_div < 1.02)
	{
		// 角度除数接近 1（无多圈扩展），直接使用当前角度
		motor_now->m_pos_pid_now = angle_now;
	}
	else
	{
		// 角度除数不为 1：通过检测过 0° 边界（0↔360°）来累积多圈角度，
		// 使位置 PID 能控制超过一圈的位置
		if (angle_now < 90.0 && motor_now->m_pid_div_angle_last > 270.0)
		{
			// 正向经过 0° 边界（从 ~360° 跳到 ~0°）
			motor_now->m_pid_div_angle_accumulator += 360.0 / conf_now->p_pid_ang_div;
			utils_norm_angle((float *)&motor_now->m_pid_div_angle_accumulator);
		}
		else if (angle_now > 270.0 && motor_now->m_pid_div_angle_last < 90.0)
		{
			// 反向经过 0° 边界（从 ~0° 跳到 ~360°）
			motor_now->m_pid_div_angle_accumulator -= 360.0 / conf_now->p_pid_ang_div;
			utils_norm_angle((float *)&motor_now->m_pid_div_angle_accumulator);
		}

		motor_now->m_pid_div_angle_last = angle_now;

		// 最终位置 = 多圈累计值 + 当前角度 / 角度除数
		motor_now->m_pos_pid_now = motor_now->m_pid_div_angle_accumulator + angle_now / conf_now->p_pid_ang_div;
		utils_norm_angle((float *)&motor_now->m_pos_pid_now);
	}

#ifdef AD2S1205_SAMPLE_GPIO
	// =========================================================================
	// 步骤 60：释放 AD2S1205 采样引脚（上升沿，结束本拍角度采样）
	// =========================================================================
	// 在步骤 11 拉低 SAMPLE 引脚触发锁存，现在控制计算完成，
	// 恢复高电平为下一个拍的下降沿触发做准备
	// Release sample in the AD2S1205 resolver IC.
	palSetPad(AD2S1205_SAMPLE_GPIO, AD2S1205_SAMPLE_PIN);
#endif

	// =========================================================================
	// 步骤 61：调用通用 MC ISR 结束回调（计时、故障检测、速度/电流采样等）
	// =========================================================================
	// mc_interface_mc_timer_isr 在每个控制周期末尾执行：
	//   - 采样记录（供外部读取的运行时数据）
	//   - 故障后保护（欠/过压、过温、过流冲击检测）
	//   - 制动信号处理
	//   - 运行计时统计
#ifdef HW_HAS_DUAL_MOTORS
	mc_interface_mc_timer_isr(is_second_motor);
#else
	mc_interface_mc_timer_isr(false);
#endif

	// =========================================================================
	// 步骤 62：清除 ISR 运行中标志，记录本次 ADC 中断的执行耗时
	// =========================================================================
	// m_isr_motor：在中断期间用于防止主线程访问共享数据，现在可安全清零
	m_isr_motor = 0;
	// 记录从 t_start 到现在的时间差（单位：秒），用于性能监控和诊断
	m_last_adc_isr_duration = timer_seconds_elapsed_since(t_start);
}

// Private functions

/**
 * @brief timer_update - FOC 定时器周期任务（每 1ms 调用一次）
 *
 * 本函数在 timer_thread 中每毫秒被调用，负责执行所有不需要在 ADC 中断中完成的
 * 低频但周期性的 FOC 控制任务，主要包括：
 *   1. 弱磁（Field Weakening）运行更新
 *   2. 电机参数温度补偿（定子电阻 / 电流 Ki）
 *   3. 调制停止判断（电流为零时关闭 PWM）
 *   4. 开环最小转速机制（低速保护/起动辅助）
 *   5. 强制相位覆盖期间的观测器状态预设
 *   6. 采样统计累加（供外部平均值查询使用）
 *   7. 观测器增益自适应缩放
 *   8. 在线电阻估算（自适应磁通量观测器扩展）
 *   9. 电流偏置在线校准（电机未被驱动时）
 *
 * @param motor  指向当前电机全状态结构的指针（支持双电机时区分 m_motor_1/m_motor_2）
 * @param dt     本次调用的时间步长（单位：秒，通常约 0.001s）
 */
static void timer_update(motor_all_state_t *motor, float dt)
{
	// =========================================================================
	// 步骤 1：运行弱磁（Field Weakening）更新
	// =========================================================================
	// foc_run_fw 根据当前转速和电压余量计算并更新弱磁电流 m_i_fw_set。
	// 弱磁电流会在后续电流控制中叠加到 d 轴目标电流（id_target），
	// 使电机在高转速区间能够继续提升转速（以牺牲部分转矩为代价）。
	foc_run_fw(motor, dt);

	// 获取当前有效配置指针，后续所有参数查询均使用此快照，避免多次解引用
	const mc_configuration *conf_now = motor->m_conf;

	// =========================================================================
	// 步骤 2：电机参数温度补偿
	// =========================================================================
	// 定子电阻 R 与电流积分器增益 Ki 均随温度线性升高（铜的电阻温度系数约 0.386%/°C）。
	// 若电机温度传感器有效（> -30°C），则依据当前滤波温度计算补偿系数 comp_fact，
	// 并将补偿后的值写入 m_res_temp_comp 和 m_current_ki_temp_comp，
	// 以便电流控制器在高温下保持精度，避免因电阻偏高导致的电流控制误差。
	if (mc_interface_temp_motor_filtered() > -30.0)
	{
		// comp_fact = 1 + α * (T_now - T_base)，α = 0.00386 /°C（铜温度系数）
		float comp_fact = 1.0 + 0.00386 * (mc_interface_temp_motor_filtered() - conf_now->foc_temp_comp_base_temp);
		// 将额定电阻乘以补偿系数，得到当前温度下的等效定子电阻
		motor->m_res_temp_comp = conf_now->foc_motor_r * comp_fact;
		// 同理对电流 PI 积分增益 Ki 做温度补偿
		motor->m_current_ki_temp_comp = conf_now->foc_current_ki * comp_fact;
	}
	else
	{
		// 传感器无效或温度异常（< -30°C），使用未补偿的额定值，避免错误补偿
		motor->m_res_temp_comp = conf_now->foc_motor_r;
		motor->m_current_ki_temp_comp = conf_now->foc_current_ki;
	}

	// =========================================================================
	// 步骤 3：判断是否需要停止调制（关闭 PWM 输出）
	// =========================================================================
	// 当处于电流/开环模式且 iq/id/弱磁电流均低于最小阈值时，认为上层已请求停机。
	// 使用系统锁（utils_sys_lock_cnt）保护临界区，确保与 ISR 的并发安全。
	//
	// 注意：弱磁电流不为 0 时不能立即停止，因为弱磁需要保持 d 轴电流以维持磁场抑制。
	utils_sys_lock_cnt(); // 进入临界区（禁止更高优先级线程/中断打断）

	// 3a. 以 dt 为步长将电流关闭延时 m_current_off_delay 逐步减少到 0。
	//     该延时由上层通过 mcpwm_foc_set_current_off_delay 设置，
	//     用于在零电流命令后延迟一段时间再真正停止 PWM（例如滑行到停止）。
	utils_step_towards((float *)&motor->m_current_off_delay, 0.0, dt);

	// 3b. 仅在以下全部条件满足时才执行停机：
	//   - 未开启相位覆盖（m_phase_override == false，即非手动注入相位）
	//   - 电机当前处于运行状态（MC_STATE_RUNNING）
	//   - 控制模式是受影响的模式之一（电流/制动/手刹/开环等）
	if (!motor->m_phase_override && motor->m_state == MC_STATE_RUNNING &&
		(motor->m_control_mode == CONTROL_MODE_CURRENT ||
		 motor->m_control_mode == CONTROL_MODE_CURRENT_BRAKE ||
		 motor->m_control_mode == CONTROL_MODE_HANDBRAKE ||
		 motor->m_control_mode == CONTROL_MODE_OPENLOOP ||
		 motor->m_control_mode == CONTROL_MODE_OPENLOOP_PHASE))
	{

		// 3c. 读取最小电流阈值。
		//     当 cc_min_current 被设为 0 且电机已被释放时，强制使用 0.001A 作为最小值，
		//     以允许在零目标电流时正常停止（避免永远无法停机的边界情况）。
		float min_current = conf_now->cc_min_current;
		if (min_current < 0.001 && get_motor_now()->m_motor_released)
		{
			min_current = 0.001; // 确保停机条件可以达到
		}

		// 3d. 若 q 轴目标电流、d 轴目标电流、弱磁电流均低于最小阈值，
		//     且电流关闭延时也已耗尽（< dt），则正式停机：
		//     - 控制模式切换为 NONE（无控制）
		//     - 电机状态切换为 OFF
		//     - 调用 stop_pwm_hw 硬件级关闭 PWM 输出
		if (fabsf(motor->m_iq_set) < min_current &&
			fabsf(motor->m_id_set) < min_current &&
			motor->m_i_fw_set < min_current &&
			motor->m_current_off_delay < dt)
		{
			motor->m_control_mode = CONTROL_MODE_NONE; // 清除控制模式
			motor->m_state = MC_STATE_OFF;			   // 设置电机为停止状态
			stop_pwm_hw(motor);						   // 硬件级停止 PWM
		}
	}
	utils_sys_unlock_cnt(); // 退出临界区（恢复中断/线程调度）

	// =========================================================================
	// 步骤 4a（调试用，编译时禁用）：开环定时器实验波形绘制
	// =========================================================================
	// 该代码块仅在 #if 1 时生效（当前为 #if 0，即不编译）。
	// 作用：每 10 次调用绘制一次 m_min_rpm_timer 和 m_min_rpm_hyst_timer 的时序曲线，
	// 用于在 VESC Tool 的实验波形区观察开环定时器状态，便于调试开环起动参数。
	// Use this to study the openloop timers under experiment plot
#if 0
	{
		static bool plot_started = false;
		static int plot_div = 0;
		static float plot_int = 0.0;
		static int get_fw_version_cnt = 0;

		if (commands_get_fw_version_sent_cnt() != get_fw_version_cnt) {
			get_fw_version_cnt = commands_get_fw_version_sent_cnt();
			plot_started = false;
		}

		plot_div++;
		if (plot_div >= 10) {
			plot_div = 0;
			if (!plot_started) {
				plot_started = true;
				commands_init_plot("Time", "Val");
				commands_plot_add_graph("m_min_rpm_timer");
				commands_plot_add_graph("m_min_rpm_hyst_timer");
			}

			commands_plot_set_graph(0);
			commands_send_plot_points(plot_int, motor->m_min_rpm_timer);
			commands_plot_set_graph(1);
			commands_send_plot_points(plot_int, motor->m_min_rpm_hyst_timer);
			plot_int++;
		}
	}
#endif

	// =========================================================================
	// 步骤 4b（调试用，编译时禁用）：观测器状态 XY 波形绘制
	// =========================================================================
	// 同上，当前为 #if 0 不参与编译。
	// 作用：将观测器内部状态 x1/x2 以 XY 形式绘制，用于观察观测器轨迹的圆形收敛情况，
	// 以及计算磁通量幅值 mag = sqrt(x1^2 + x2^2)，判断观测器是否稳定跟踪。
	// Use this to study the observer state in a XY-plot
#if 0
	{
		static bool plot_started = false;
		static int plot_div = 0;
		static int get_fw_version_cnt = 0;

		if (commands_get_fw_version_sent_cnt() != get_fw_version_cnt) {
			get_fw_version_cnt = commands_get_fw_version_sent_cnt();
			plot_started = false;
		}

		plot_div++;
		if (plot_div >= 10) {
			plot_div = 0;
			if (!plot_started) {
				plot_started = true;
				commands_init_plot("X1", "X2");
				commands_plot_add_graph("Observer");
				commands_plot_add_graph("Observer Mag");
			}

			commands_plot_set_graph(0);
			commands_send_plot_points(m_motor_1.m_observer_x1, m_motor_1.m_observer_x2);
			float mag = NORM2_f(m_motor_1.m_observer_x1, m_motor_1.m_observer_x2);
			commands_plot_set_graph(1);
			commands_send_plot_points(0.0, mag);
		}
	}
#endif

	// =========================================================================
	// 步骤 5：计算开环最小转速机制所需的各时序参数
	// =========================================================================
	// 该机制用于低速无感（无编码器）场景：当实测转速低于最小可观测转速时，
	// 通过"开环相位覆盖"强制电机以最低转速运行，以确保观测器能重新锁相。
	// 整个过程分三段：
	//   t_lock    — 锁定段，开环相位保持不动（rpm = 0），使电流充分建立
	//   t_ramp    — 斜坡段，开环转速从 0 线性爬升到 openloop_rpm_max
	//   t_const   — 恒定段，保持 openloop_rpm_max 直到观测器重新锁相

	// 5a. 读取三个时间段的配置值
	float t_lock = conf_now->foc_sl_openloop_time_lock; // 锁定时间（秒）
	float t_ramp = conf_now->foc_sl_openloop_time_ramp; // 爬坡时间（秒）
	float t_const = conf_now->foc_sl_openloop_time;		// 恒定运行时间（秒）

	// 5b. 估算当前运行所需的开环转速（基于 q 轴电流滤波值）
	//     openloop_current 越大，表示负载越重，需要更高的开环转速来保证电流建立
	float openloop_current = fabsf(motor->m_motor_state.iq_filter);
	openloop_current += conf_now->foc_sl_openloop_boost_q; // 加上 boost 偏置，保证最小开环电流驱动
	if (conf_now->foc_sl_openloop_max_q > 0.0)
	{
		// 若配置了最大 q 轴开环电流限制，则截断不让 openloop_current 超出
		utils_truncate_number(&openloop_current, 0.0, conf_now->foc_sl_openloop_max_q);
	}

	// 5c. 将 openloop_current 映射为开环最大转速
	//     电流从 0 到 l_current_max 对应转速从 foc_openloop_rpm_low 到 foc_openloop_rpm
	//     轻载时使用较低的开环转速，重载时使用较高的开环转速
	float openloop_rpm_max = utils_map(openloop_current,
									   0.0, conf_now->l_current_max,
									   conf_now->foc_openloop_rpm_low * conf_now->foc_openloop_rpm,
									   conf_now->foc_openloop_rpm);

	// 5d. 将 openloop_rpm_max 限制不超过配置的最大开环转速
	utils_truncate_number_abs(&openloop_rpm_max, conf_now->foc_openloop_rpm);

	// 5e. 根据当前所处的时序段（lock/ramp/const）确定实际使用的开环转速
	//     对于编码器模式，跳过时序分段直接使用 openloop_rpm_max
	float openloop_rpm = openloop_rpm_max;
	if (conf_now->foc_sensor_mode != FOC_SENSOR_MODE_ENCODER)
	{
		// 计算距离开环起动已经过去多少时间（time_fwd = 总时间 - 剩余时间）
		float time_fwd = t_lock + t_ramp + t_const - motor->m_min_rpm_timer;
		if (time_fwd < t_lock)
		{
			// 处于锁定段：开环转速为 0，相位保持不动，让电流先建立
			openloop_rpm = 0.0;
		}
		else if (time_fwd < (t_lock + t_ramp))
		{
			// 处于爬坡段：转速从 0 线性插值到 openloop_rpm_max
			openloop_rpm = utils_map(time_fwd, t_lock,
									 t_lock + t_ramp, 0.0, openloop_rpm);
		}
		// 处于恒定段（time_fwd >= t_lock + t_ramp）：保持 openloop_rpm_max，无需额外处理
	}

	// 5f. 确保 openloop_rpm 最终不超过 openloop_rpm_max（安全截断）
	utils_truncate_number_abs(&openloop_rpm, openloop_rpm_max);

	// -------------------------------------------------------------------------
	// 5g. 计算每个 dt 周期开环相位应增加的角速度增量（弧度）
	// -------------------------------------------------------------------------
	// add_min_speed = 开环转速对应的角速度（rad/s）× dt（s）= 本周期相位增量（rad）
	// 方向由占空比符号决定：占空比 > 0 为正转，< 0 为反转
	float add_min_speed = 0.0;
	if (motor->m_motor_state.duty_now > 0.0)
	{
		// 正转：相位正向增加
		add_min_speed = RPM2RADPS_f(openloop_rpm) * dt;
	}
	else
	{
		// 反转：相位负向增加
		add_min_speed = -RPM2RADPS_f(openloop_rpm) * dt;
	}

	// -------------------------------------------------------------------------
	// 5h. 更新编码器无索引时的开环相位（用于编码器未找到 Index 信号时）
	// -------------------------------------------------------------------------
	// m_phase_now_encoder_no_index 是当编码器 Index 未触发时，
	// 以开环方式维持的相位估计，确保 d/q 轴定向不丢失。
	// Open loop encoder angle for when the index is not found
	motor->m_phase_now_encoder_no_index += add_min_speed;
	// 将相位归一化到 [-π, π] 范围，防止数值无限增大
	utils_norm_angle_rad((float *)&motor->m_phase_now_encoder_no_index);

	// -------------------------------------------------------------------------
	// 5i. 维护 m_min_rpm_hyst_timer 滞后计数器（防止因转速抖动频繁触发开环）
	// -------------------------------------------------------------------------
	// 当 PLL 估算转速 m_pll_speed 低于 openloop_rpm_max 时，
	// 滞后计时器递增。只有计时器超过 foc_sl_openloop_hyst（滞后阈值）后
	// 才真正触发开环模式，从而避免短暂的低速噪声导致误判。
	if (fabsf(motor->m_pll_speed) < RPM2RADPS_f(openloop_rpm_max) &&
		motor->m_min_rpm_hyst_timer < conf_now->foc_sl_openloop_hyst)
	{
		// 转速低于阈值，且计时器未超限：继续累积
		motor->m_min_rpm_hyst_timer += dt;
	}
	else if (motor->m_min_rpm_hyst_timer > 0.0)
	{
		// 转速已高于阈值，计时器逐渐衰减（迟滞退出）
		motor->m_min_rpm_hyst_timer -= dt;
	}

	// -------------------------------------------------------------------------
	// 5j. 制动模式或占空比极小时不使用最小转速保护机制
	// -------------------------------------------------------------------------
	// 电流制动（CONTROL_MODE_CURRENT_BRAKE）或实际占空比趋近于零时，
	// 电机本就无需开环支撑——强制清零所有相关计时器以避免误触发开环覆盖。
	// Don't use this in brake mode.
	if (motor->m_control_mode == CONTROL_MODE_CURRENT_BRAKE ||
		(motor->m_state == MC_STATE_RUNNING && fabsf(motor->m_motor_state.duty_now) < 0.001))
	{
		motor->m_min_rpm_hyst_timer = 0.0;		  // 清除滞后计时器
		motor->m_min_rpm_timer = 0.0;			  // 清除开环运行计时器
		motor->m_phase_observer_override = false; // 关闭相位覆盖标志
	}

	// =========================================================================
	// 步骤 6：观测器相位覆盖（开环起动与锁相恢复逻辑）
	// =========================================================================
	// 当 m_min_rpm_hyst_timer 达到滞后阈值且 m_min_rpm_timer 已归零时，
	// 说明真的检测到低速无法观测，于是重新启动开环计时序列：
	//   m_min_rpm_timer = t_lock + t_ramp + t_const（总开环时间，倒计时）
	//   started_now 标志仅在本次真正新启动时为 true，用于一次性相位修正

	bool started_now = false;
	if (motor->m_min_rpm_hyst_timer >= conf_now->foc_sl_openloop_hyst &&
		motor->m_min_rpm_timer <= 0.0001)
	{
		// 滞后计时器超限且当前没有运行中的开低速序列：触发新的开环起动
		motor->m_min_rpm_timer = t_lock + t_ramp + t_const;
		started_now = true; // 标记本次为首次触发
	}

	// 若电机不在运行状态，重置开环计时器（防止在停机后再次进入运行时残留计时）
	if (motor->m_state != MC_STATE_RUNNING)
	{
		motor->m_min_rpm_timer = 0.0;
	}

	if (motor->m_min_rpm_timer > 0.0)
	{
		// ---------------------------------------------------------------
		// 6a. 开环运行中：持续用 add_min_speed 推进观测器覆盖相位
		// ---------------------------------------------------------------
		motor->m_phase_now_observer_override += add_min_speed;

		// ---------------------------------------------------------------
		// 6b. 首次触发时施加 ±60° 的相位修正（解决卡转问题）
		// ---------------------------------------------------------------
		// 电机卡转时通常处于距真实 d 轴约 90° 的位置，
		// 预先修正 ±60°（M_PI/3），可以更快地从卡转状态中脱出并重建旋转磁场。
		// When the motor gets stuck it tends to be 90 degrees off, so start the open loop
		// sequence by correcting with 60 degrees.
		if (started_now)
		{
			if (motor->m_motor_state.duty_now > 0.0)
			{
				// 正转方向：相位超前 60°
				motor->m_phase_now_observer_override += M_PI / 3.0;
			}
			else
			{
				// 反转方向：相位滞后 60°
				motor->m_phase_now_observer_override -= M_PI / 3.0;
			}
		}

		// 归一化相位到 [-π, π]，防止溢出
		utils_norm_angle_rad((float *)&motor->m_phase_now_observer_override);

		// ---------------------------------------------------------------
		// 6c. 激活相位覆盖，倒计时递减，同时清零滞后计时器防重复触发
		// ---------------------------------------------------------------
		motor->m_phase_observer_override = true; // 告知 control_current 使用覆盖相位
		motor->m_min_rpm_timer -= dt;			 // 开环剩余时间计数器递减
		motor->m_min_rpm_hyst_timer = 0.0;		 // 清零滞后计时器，防止重复启动

		// ---------------------------------------------------------------
		// 6d. 预设观测器状态 x1/x2，以加速观测器在退出开环后重新锁相
		// ---------------------------------------------------------------
		// 方法：基于当前开环覆盖相位 + 占空比方向 * 45°，
		// 计算磁通量向量的 cos/sin 分量并乘以额定磁通量 flux_linkage，
		// 作为观测器内部状态的预设值，使观测器退出开环时更快收敛。
		// Set observer state to help it start tracking when leaving open loop.
		float s, c;
		utils_fast_sincos_better(
			motor->m_phase_now_observer_override + SIGN(motor->m_motor_state.duty_now) * M_PI / 4.0,
			&s, &c);
		// x1_override = cos(θ_override + 45°) × Ψ_r（d 轴磁通量分量预设）
		motor->m_observer_x1_override = c * conf_now->foc_motor_flux_linkage;
		// x2_override = sin(θ_override + 45°) × Ψ_r（q 轴磁通量分量预设）
		motor->m_observer_x2_override = s * conf_now->foc_motor_flux_linkage;
	}
	else
	{
		// ---------------------------------------------------------------
		// 6e. 开环结束（或从未启动）：恢复观测器自主估算相位，关闭覆盖
		// ---------------------------------------------------------------
		// 将覆盖相位同步到观测器当前输出，保证切换瞬间无相位突变
		motor->m_phase_now_observer_override = motor->m_phase_now_observer;
		motor->m_phase_observer_override = false; // 关闭覆盖标志，control_current 恢复使用观测器相位
	}

	// =========================================================================
	// 步骤 7：采样统计累加（用于外部实验波形数据上报）
	// =========================================================================
	// 仅在电机处于运行状态（MC_STATE_RUNNING）时进行统计，
	// 将 dq 坐标系的电流幅值和电压幅值分别累加到 avg_current_tot / avg_voltage_tot，
	// 并增加样本计数 sample_num，供上层周期性读取并求平均后上报给 VESC Tool。
	// Samples
	if (motor->m_state == MC_STATE_RUNNING)
	{
		const volatile float vd_tmp = motor->m_motor_state.vd; // d 轴电压（直轴）
		const volatile float vq_tmp = motor->m_motor_state.vq; // q 轴电压（交轴）
		const volatile float id_tmp = motor->m_motor_state.id; // d 轴电流（励磁分量）
		const volatile float iq_tmp = motor->m_motor_state.iq; // q 轴电流（转矩分量）

		// 累加电流向量模 |I| = sqrt(id^2 + iq^2)
		motor->m_samples.avg_current_tot += NORM2_f(id_tmp, iq_tmp);
		// 累加电压向量模 |V| = sqrt(vd^2 + vq^2)
		motor->m_samples.avg_voltage_tot += NORM2_f(vd_tmp, vq_tmp);
		// 增加有效样本数（后续平均需除以该值）
		motor->m_samples.sample_num++;
	}

	// =========================================================================
	// 步骤 8：观测器增益自适应缩放（基于母线电压与占空比动态调整）
	// =========================================================================
	// 低占空比（低速）时观测器信噪比差，需要降低增益；
	// 高占空比（高速）时信噪比好，使用完整增益。
	// 采用 utils_map 实现线性插值：
	//   duty 从 0 到 (40/v_bus) 对应 gamma 从 0 到 foc_observer_gain
	// 其中 40/v_bus 近似为母线电压 40V 时占空比 = 1.0（归一化参考点）
	// Observer gain scaling, based on bus voltage and duty cycle
	float gamma_tmp = utils_map(fabsf(motor->m_motor_state.duty_now),
								0.0, 40.0 / motor->m_motor_state.v_bus,
								0, conf_now->foc_observer_gain);

	// 增益下限保护：不低于 foc_observer_gain_slow × foc_observer_gain
	// foc_observer_gain_slow 是用户在 VESC Tool 设置的低速增益比例（0~1），
	// 防止增益过小导致观测器在低速时完全失去跟踪能力
	if (gamma_tmp < (conf_now->foc_observer_gain_slow * conf_now->foc_observer_gain))
	{
		gamma_tmp = conf_now->foc_observer_gain_slow * conf_now->foc_observer_gain;
	}

	// 4.0 scaling is kind of arbitrary, but it should make configs from old VESC Tools more likely to work.
	// 最终增益乘以 4.0，这是历史兼容系数（旧版 VESC Tool 工具导出的参数在此系数下能正常工作）
	motor->m_gamma_now = gamma_tmp * 4.0;

	// =========================================================================
	// 步骤 9：在线定子电阻估算（自适应磁通观测器扩展）
	// =========================================================================
	// 算法来源文献：
	//   "An adaptive flux observer for the permanent magnet synchronous motor"
	//   DOI: https://doi.org/10.1002/acs.2587
	// 原理：利用梯度下降最小化电流估算误差，对定子电阻 R 进行在线自适应更新。
	// m_r_est_state 为内部状态变量，m_res_est 为对外输出的估算电阻值。
	// Run resistance observer
	// See "An adaptive flux observer for the permanent magnet synchronous motor"
	// https://doi.org/10.1002/acs.2587
	{
		// 9a. 估算增益步长（决定电阻收敛速度，值越小收敛越慢但稳定性越好）
		float res_est_gain = 0.00002;

		// 9b. 计算电流幅值平方 |I|^2 = i_abs^2（省去开方，直接使用平方量参与梯度计算）
		float i_abs_sq = SQ(motor->m_motor_state.i_abs);

		// 9c. 由内部状态 m_r_est_state 计算本周期对外输出的电阻估算值
		//     m_res_est = m_r_est_state - 0.5 * gain * L * |I|^2
		//     此修正项补偿了状态方程中电感电压对电阻引起的耦合误差
		motor->m_res_est = motor->m_r_est_state - 0.5 * res_est_gain * conf_now->foc_motor_l * i_abs_sq;

		// 9d. 计算电阻状态更新速率 res_dot（梯度方向的导数）
		//     res_dot = -gain × ( R_est × |I|^2
		//                       + ω_est × (i_β × x1 - i_α × x2)   ← 反电动势项
		//                       - (i_α × v_α + i_β × v_β) )         ← 功率反馈项
		//     其中：
		//       i_α/i_β   — 静止坐标系电流分量
		//       x1/x2     — 观测器内部磁通量状态（来自 m_observer_state）
		//       ω_est     — m_speed_est_fast 快速速度估算（rad/s）
		//       v_α/v_β   — 静止坐标系电压分量
		float res_dot = -res_est_gain * (motor->m_res_est * i_abs_sq + motor->m_speed_est_fast * (motor->m_motor_state.i_beta * motor->m_observer_state.x1 - motor->m_motor_state.i_alpha * motor->m_observer_state.x2) -
										 (motor->m_motor_state.i_alpha * motor->m_motor_state.v_alpha + motor->m_motor_state.i_beta * motor->m_motor_state.v_beta));

		// 9e. 对内部状态执行欧拉积分更新：r_est_state += res_dot × dt
		motor->m_r_est_state += res_dot * dt;

		// 9f. 将估算状态限制在合理范围内，防止发散
		//     下限：额定电阻 × 0.25（最小 25%，防止估算值过低导致不稳定）
		//     上限：额定电阻 × 3.0 （最大 300%，防止估算值因噪声飞走）
		utils_truncate_number((float *)&motor->m_r_est_state, conf_now->foc_motor_r * 0.25, conf_now->foc_motor_r * 3.0);
	}

	// =========================================================================
	// 步骤 10：电流偏置在线校准（电机不驱动时低通滤波更新偏置）
	// =========================================================================
	// 条件：电机处于 MC_STATE_OFF（完全不输出 PWM），且用户在 foc_offsets_cal_mode
	// 的 bit2（第 3 位）置位，表示允许在停机时进行偏置自动校准。
	// 原理：ADC 采样到的三相电流（m_currents_adc）在电机不通电时应为零，
	//       实测到的非零值即为 ADC 偏置误差。
	//       以极小的低通系数 0.0001 对 foc_offsets_current 进行超慢速滤波，
	//       逐步消除温度漂移和长期工作累积的 ADC 零点偏差，提升电流测量精度。
	// Current offset calibration if motor is undriven
	if (motor->m_state == MC_STATE_OFF && (motor->m_conf->foc_offsets_cal_mode & (1 << 2)))
	{
		// 对三相 ADC 采样偏置进行超慢速低通滤波更新（时间常数约 10000 步 = 10 秒）
		UTILS_LP_FAST(motor->m_conf->foc_offsets_current[0], motor->m_currents_adc[0], 0.0001); // A 相电流 ADC 偏置更新
		UTILS_LP_FAST(motor->m_conf->foc_offsets_current[1], motor->m_currents_adc[1], 0.0001); // B 相电流 ADC 偏置更新
		UTILS_LP_FAST(motor->m_conf->foc_offsets_current[2], motor->m_currents_adc[2], 0.0001); // C 相电流 ADC 偏置更新
	}
}

static THD_FUNCTION(timer_thread, arg)
{
	(void)arg;

	chRegSetThreadName("foc timer");

	for (;;)
	{
		const float dt = 0.001;

		if (timer_thd_stop)
		{
			timer_thd_stop = false;
			return;
		}

		timer_update((motor_all_state_t *)&m_motor_1, dt);
#ifdef HW_HAS_DUAL_MOTORS
		timer_update((motor_all_state_t *)&m_motor_2, dt);
#endif

#ifdef HW_HAS_INPUT_CURRENT_SENSOR
		static uint16_t delay_current_offset_measurement = 0;

		if (delay_current_offset_measurement < 1000)
		{
			delay_current_offset_measurement++;
		}
		else
		{
			if (delay_current_offset_measurement == 1000)
			{
				delay_current_offset_measurement++;
				MEASURE_INPUT_CURRENT_OFFSET();
			}
		}
#endif

		chThdSleepMilliseconds(1);
	}
}

static void hfi_update(volatile motor_all_state_t *motor, float dt)
{
	(void)dt;
	float rpm_abs = fabsf(RADPS2RPM_f(motor->m_speed_est_fast));

	if (rpm_abs > motor->m_conf->foc_sl_erpm_hfi)
	{
		motor->m_hfi.angle = motor->m_phase_now_observer;
		motor->m_hfi.double_integrator = -motor->m_speed_est_fast;
	}

	if (motor->m_hfi.ready)
	{
		bool est_done = motor->m_hfi.est_done_cnt >= motor->m_conf->foc_hfi_start_samples;

		if ((motor->m_conf->foc_sensor_mode == FOC_SENSOR_MODE_HFI_V4 ||
			 motor->m_conf->foc_sensor_mode == FOC_SENSOR_MODE_HFI_V5) &&
			est_done)
		{
			// Nothing done here, the update is done in the interrupt.
		}
		else if ((motor->m_conf->foc_sensor_mode == FOC_SENSOR_MODE_HFI_V2 ||
				  motor->m_conf->foc_sensor_mode == FOC_SENSOR_MODE_HFI_V3) &&
				 est_done)
		{
			// Nothing done here, the update is done in the interrupt.

			// Enable to set the observer position to the HFI angle for plotting the error in the position plot RT page in VESC Tool. Just
			// remember that enabling this will make the transition to using the observer bad.
#if 0
			float s, c;
			utils_fast_sincos_better(motor->m_hfi.angle, &s, &c);
			motor->m_observer_x1 = c * motor->m_conf->foc_motor_flux_linkage;
			motor->m_observer_x2 = s * motor->m_conf->foc_motor_flux_linkage;
#endif

			// Enable to plot the sample together with encoder position
#if 0

			commands_plot_set_graph(0);
			commands_send_plot_points(motor->m_hfi_plot_sample, ind_a);
			commands_plot_set_graph(1);
			commands_send_plot_points(motor->m_hfi_plot_sample, RAD2DEG_f(motor->m_phase_now_encoder) / 4e6);
			motor->m_hfi_plot_sample++;
#endif
		}
		else
		{
			if (motor->m_conf->foc_hfi_amb_mode == FOC_AMB_MODE_SIX_VECTOR || est_done)
			{
				float real_bin1, imag_bin1, real_bin2, imag_bin2;
				motor->m_hfi.fft_bin1_func((float *)motor->m_hfi.buffer, &real_bin1, &imag_bin1);
				motor->m_hfi.fft_bin2_func((float *)motor->m_hfi.buffer, &real_bin2, &imag_bin2);

				float mag_bin_1 = NORM2_f(imag_bin1, real_bin1);
				float angle_bin_1 = -utils_fast_atan2(imag_bin1, real_bin1);

				// float mag_bin_2 = NORM2_f(imag_bin2, real_bin2);
				float angle_bin_2 = -utils_fast_atan2(imag_bin2, real_bin2) / 2.0;

				// Assuming this thread is much faster than it takes to fill the HFI buffer completely,
				// we should lag 1/2 HFI buffer behind in phase. Compensate for that here.
				float dt_sw;
				if (motor->m_conf->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7)
				{
					dt_sw = 1.0 / motor->m_conf->foc_f_zv;
				}
				else
				{
					dt_sw = 1.0 / (motor->m_conf->foc_f_zv / 2.0);
				}
				angle_bin_2 += motor->m_pll_speed * ((float)motor->m_hfi.samples / 2.0) * dt_sw;

				if (fabsf(utils_angle_difference_rad(angle_bin_2 + M_PI, motor->m_hfi.angle)) <
					fabsf(utils_angle_difference_rad(angle_bin_2, motor->m_hfi.angle)))
				{
					angle_bin_2 += M_PI;
				}

				if (motor->m_hfi.est_done_cnt < motor->m_conf->foc_hfi_start_samples)
				{
					motor->m_hfi.est_done_cnt++;

					if (fabsf(utils_angle_difference_rad(angle_bin_2, angle_bin_1)) > (M_PI / 2.0))
					{
						motor->m_hfi.flip_cnt++;
					}
				}

				if (motor->m_hfi.est_done_cnt >= motor->m_conf->foc_hfi_start_samples)
				{
					if (motor->m_hfi.flip_cnt >= (motor->m_conf->foc_hfi_start_samples / 2))
					{
						angle_bin_2 += M_PI;
					}
					motor->m_hfi.flip_cnt = 0;

					if (motor->m_conf->foc_sensor_mode == FOC_SENSOR_MODE_HFI_START)
					{
						float s, c;
						utils_fast_sincos_better(angle_bin_2, &s, &c);
						motor->m_observer_state.x1 = c * motor->m_conf->foc_motor_flux_linkage;
						motor->m_observer_state.x2 = s * motor->m_conf->foc_motor_flux_linkage;
					}
				}

				motor->m_hfi.angle = angle_bin_2;
				utils_norm_angle_rad((float *)&motor->m_hfi.angle);

				// As angle_bin_1 is based on saturation, it is only accurate when the motor current is low. It
				// might be possible to compensate for that, which would allow HFI on non-salient motors.
				//			m_hfi.angle = angle_bin_1;

				if (motor->m_hfi_plot_en == 1)
				{
					static float hfi_plot_div = 0;
					hfi_plot_div++;

					if (hfi_plot_div >= 8)
					{
						hfi_plot_div = 0;

						float real_bin0, imag_bin0;
						motor->m_hfi.fft_bin0_func((float *)motor->m_hfi.buffer, &real_bin0, &imag_bin0);
						float offset = real_bin0;
						float amplitude = NORM2_f(real_bin2, imag_bin2) * 2.0;
						float Ld_est = 1.0 / (offset + amplitude);
						float Lq_est = 1.0 / (offset - amplitude);

						float L_est = (Ld_est + Lq_est) / 2.0;
						float ld_lq_diff = (Lq_est - Ld_est);

						commands_plot_set_graph(0);
						commands_send_plot_points(motor->m_hfi_plot_sample, motor->m_hfi.angle);

						commands_plot_set_graph(1);
						commands_send_plot_points(motor->m_hfi_plot_sample, angle_bin_1);

						commands_plot_set_graph(2);
						commands_send_plot_points(motor->m_hfi_plot_sample, ld_lq_diff * 1e6);

						commands_plot_set_graph(3);
						commands_send_plot_points(motor->m_hfi_plot_sample, (0.5 / mag_bin_1) * 1e6);

						commands_plot_set_graph(4);
						commands_send_plot_points(motor->m_hfi_plot_sample, L_est * 1e6);

						motor->m_hfi_plot_sample++;
					}
				}
				else if (motor->m_hfi_plot_en == 2)
				{
					static float hfi_plot_div = 0;
					hfi_plot_div++;

					if (hfi_plot_div >= 8)
					{
						hfi_plot_div = 0;

						if (motor->m_hfi_plot_sample >= motor->m_hfi.samples)
						{
							motor->m_hfi_plot_sample = 0;
						}

						commands_plot_set_graph(0);
						commands_send_plot_points(motor->m_hfi_plot_sample, motor->m_hfi.buffer_current[(int)motor->m_hfi_plot_sample]);

						commands_plot_set_graph(1);
						commands_send_plot_points(motor->m_hfi_plot_sample, motor->m_hfi.buffer[(int)motor->m_hfi_plot_sample] * 1e6);

						motor->m_hfi_plot_sample++;
					}
				}
			}
			else
			{
				// In m_hfi.buffer[10] Temporary sample storage
				// In m_hfi.buffer[1] The sample sum for the positive current are integrated
				// In m_hfi.buffer[2] Sample counter
				// In m_hfi.buffer[3] The sample sum for the negative (or 0) current are integrated
				// In m_hfi.buffer[4] Sample counter
				// In m_hfi.buffer[5] Last sum positive
				// In m_hfi.buffer[6] Last sum negative
				// In m_hfi.buffer[7] Last difference

				// This version uses positive and negative D-current. For some reason the HFI is not as stable when
				// running negative D-current.
				if (motor->m_conf->foc_hfi_amb_mode == FOC_AMB_MODE_D_DOUBLE_PULSE)
				{
					if (motor->m_hfi.est_done_cnt < (motor->m_conf->foc_hfi_start_samples * 0.2))
					{
						motor->m_hfi.buffer[1] = 0.0;
						motor->m_hfi.buffer[2] = 0.0;
						motor->m_hfi.buffer[3] = 0.0;
						motor->m_hfi.buffer[4] = 0.0;
						motor->m_hfi.ind = 10;
						motor->m_motor_state.id_target = 0.0;
						motor->m_motor_state.id_override_hfi = true;
					}
					else if (motor->m_hfi.est_done_cnt < (motor->m_conf->foc_hfi_start_samples * 0.5))
					{
						motor->m_motor_state.id_target = motor->m_conf->foc_hfi_amb_current;
						motor->m_motor_state.id_override_hfi = true;
						motor->m_hfi.ind = 1;
					}
					else if (motor->m_hfi.est_done_cnt < (motor->m_conf->foc_hfi_start_samples * 0.7))
					{
						motor->m_motor_state.id_target = 0.0;
						motor->m_motor_state.id_override_hfi = true;
						motor->m_hfi.ind = 10;
					}
					else
					{
						//						if (motor->m_hfi.ind == 10) {
						//							// Flip the angle when doing the negative part as the HFI
						//							// is less stable with negative D-axis current in the axis
						//							// that we treat as the D-axis.
						//							float angle_new = motor->m_hfi.angle + M_PI;
						//							utils_norm_angle_rad(&angle_new);
						//							motor->m_hfi.angle = angle_new;
						//						}
						motor->m_motor_state.id_target = -motor->m_conf->foc_hfi_amb_current;
						motor->m_motor_state.id_override_hfi = true;
						motor->m_hfi.ind = 3;
					}
				}
				else
				{
					// This version uses positive and zero D-current
					if (motor->m_hfi.est_done_cnt < (motor->m_conf->foc_hfi_start_samples * 0.2))
					{
						motor->m_hfi.buffer[1] = 0.0;
						motor->m_hfi.buffer[2] = 0.0;
						motor->m_hfi.buffer[3] = 0.0;
						motor->m_hfi.buffer[4] = 0.0;
						motor->m_hfi.ind = 10;
						motor->m_motor_state.id_target = 0.0;
						motor->m_motor_state.id_override_hfi = true;
					}
					else if (motor->m_hfi.est_done_cnt < (motor->m_conf->foc_hfi_start_samples * 0.6))
					{
						motor->m_motor_state.id_target = motor->m_conf->foc_hfi_amb_current;
						motor->m_motor_state.id_override_hfi = true;
						motor->m_hfi.ind = 1;
					}
					else
					{
						motor->m_motor_state.id_target = 0.0;
						motor->m_motor_state.id_override_hfi = true;
						motor->m_hfi.ind = 3;
					}
				}

				if (motor->m_hfi.est_done_cnt < motor->m_conf->foc_hfi_start_samples)
				{
					motor->m_hfi.est_done_cnt++;
				}

				if (motor->m_hfi.est_done_cnt >= motor->m_conf->foc_hfi_start_samples)
				{
					motor->m_motor_state.id_target = 0.0;
					motor->m_motor_state.id_override_hfi = false;
					motor->m_hfi.ind = 10;

					motor->m_hfi.buffer[5] = motor->m_hfi.buffer[1] / motor->m_hfi.buffer[2];
					motor->m_hfi.buffer[6] = motor->m_hfi.buffer[3] / motor->m_hfi.buffer[4];
					float diff = (motor->m_hfi.buffer[6] - motor->m_hfi.buffer[5]) / motor->m_hfi.buffer[6];
					motor->m_hfi.buffer[7] = diff;

					motor->m_hfi.buffer[1] = 0.0;
					motor->m_hfi.buffer[2] = 0.0;
					motor->m_hfi.buffer[3] = 0.0;
					motor->m_hfi.buffer[4] = 0.0;

					// The single pulse version will only saturate if we are aligned. Therefore we offset
					// the signal with 15% (could be a configurable number...) as a reasonable threshold.
					if (motor->m_conf->foc_hfi_amb_mode == FOC_AMB_MODE_D_SINGLE_PULSE)
					{
						diff += (float)motor->m_conf->foc_hfi_amb_tres / 100.0;
					}

					// A flip has already been done in double pulse mode
					//					if (motor->m_conf->foc_hfi_amb_mode == FOC_AMB_MODE_D_DOUBLE_PULSE) {
					//						diff = -diff;
					//					}

					// Flip if needed
					if (diff > 0.0)
					{
						float angle_new = motor->m_hfi.angle + M_PI;
						utils_norm_angle_rad(&angle_new);
						motor->m_hfi.angle = angle_new;
					}
				}
			}
		}
	}
	else
	{
		motor->m_hfi.angle = motor->m_phase_now_observer;
		motor->m_hfi.double_integrator = -motor->m_speed_est_fast;

		motor->m_motor_state.id_target = 0.0;
		motor->m_motor_state.id_override_hfi = false;
	}
}

static THD_FUNCTION(hfi_thread, arg)
{
	(void)arg;

	chRegSetThreadName("foc hfi");

	uint32_t t_last = timer_time_now();

	for (;;)
	{
		if (hfi_thd_stop)
		{
			hfi_thd_stop = false;
			return;
		}

		float dt = timer_seconds_elapsed_since(t_last);
		t_last = timer_time_now();

		hfi_update(&m_motor_1, dt);
#ifdef HW_HAS_DUAL_MOTORS
		hfi_update(&m_motor_2, dt);
#endif

		chThdSleepMicroseconds(500);
	}
}

static THD_FUNCTION(pid_thread, arg)
{
	(void)arg;

	chRegSetThreadName("foc pid");

	uint32_t last_time = timer_time_now();

	for (;;)
	{
		if (pid_thd_stop)
		{
			pid_thd_stop = false;
			return;
		}

		switch (m_motor_1.m_conf->sp_pid_loop_rate)
		{
		case PID_RATE_25_HZ:
			chThdSleepMicroseconds(1000000 / 25);
			break;
		case PID_RATE_50_HZ:
			chThdSleepMicroseconds(1000000 / 50);
			break;
		case PID_RATE_100_HZ:
			chThdSleepMicroseconds(1000000 / 100);
			break;
		case PID_RATE_250_HZ:
			chThdSleepMicroseconds(1000000 / 250);
			break;
		case PID_RATE_500_HZ:
			chThdSleepMicroseconds(1000000 / 500);
			break;
		case PID_RATE_1000_HZ:
			chThdSleepMicroseconds(1000000 / 1000);
			break;
		case PID_RATE_2500_HZ:
			chThdSleepMicroseconds(1000000 / 2500);
			break;
		case PID_RATE_5000_HZ:
			chThdSleepMicroseconds(1000000 / 5000);
			break;
		case PID_RATE_10000_HZ:
			chThdSleepMicroseconds(1000000 / 10000);
			break;
		}

		float dt = timer_seconds_elapsed_since(last_time);
		last_time = timer_time_now();

		bool index_found = encoder_index_found();
		foc_run_pid_control_pos(index_found, dt, (motor_all_state_t *)&m_motor_1);
		foc_run_pid_control_speed(index_found, dt, (motor_all_state_t *)&m_motor_1);
#ifdef HW_HAS_DUAL_MOTORS
		foc_run_pid_control_pos(index_found, dt, (motor_all_state_t *)&m_motor_2);
		foc_run_pid_control_speed(index_found, dt, (motor_all_state_t *)&m_motor_2);
#endif
	}
}

/**
 * Run the current control loop.
 *
 * @param state_m
 * The motor state.
 *
 * Parameters that shall be set before calling this function:
 * id_target
 * iq_target
 * max_duty
 * phase
 * i_alpha
 * i_beta
 * v_bus
 *
 * Parameters that will be updated in this function:
 * i_bus
 * i_abs
 * i_abs_filter
 * v_alpha
 * v_beta
 * mod_d
 * mod_q
 * id
 * iq
 * id_filter
 * iq_filter
 * vd
 * vq
 * vd_int
 * vq_int
 * svm_sector
 *
 * @param dt
 * The time step in seconds.
 */
/**
 * @brief control_current - FOC 电流环控制核心函数（在每个 ADC 中断周期调用）
 *
 * 本函数是 VESC FOC 控制器的最核心部分，完整实现了 PMSM 的电流闭环控制。
 * 主要工作流程：
 *  1. 读取相位 sin/cos 和电气转速，判断是否启用 HFI（高频注入）模式
 *  2. Park 变换：将静止坐标系 (α,β) 电流 → 旋转坐标系 (d,q) 电流
 *  3. 一阶低通滤波 id/iq（用于慢速非反馈路径）
 *  4. d 轴增益随调制深度动态缩放（防止弱磁区域 d 轴振荡）
 *  5. PI 电流控制器：计算 vd_int、vq_int 积分项与 vd、vq 输出
 *  6. 前馈解耦：补偿 PMSM 方程中 d/q 轴交叉耦合项和反电动势
 *  7. 电压饱和与积分防饱和（anti-windup），d 轴优先（控制弱磁）
 *  8. 归一化 mod_d、mod_q，并计算母线电流、相电流幅值
 *  9. 逆 Park 变换：旋转坐标系调制量 → 静止坐标系 mod_alpha_raw/mod_beta_raw
 * 10. 调用 update_valpha_vbeta 计算实际相电压（含死区补偿）
 * 11. 更新死区补偿后的 vd/vq（用于观测器，不影响 PWM）
 * 12. 音频注入（电机发声功能，TABLE/SAMPLED 两种模式）
 * 13. HFI 高频注入（磁场极性估算，多种算法版本）
 * 14. 调用 foc_svm 生成三相 SVM 占空比，写入定时器比较寄存器
 * 15. 判断零占空比时是否切换为全下桥短路制动
 *
 * @param motor  指向电机全状态结构体的指针
 * @param dt     本次控制周期时长（秒），通常 = 1/foc_f_zv 或 2/foc_f_zv
 */
static void control_current(motor_all_state_t *motor, float dt)
{
	// =========================================================================
	// 步骤 1：基础变量初始化与 HFI 模式判断
	// =========================================================================

	// 取电机状态和配置的快速访问指针（volatile 保证编译器不重排 ISR 内访问）
	volatile motor_state_t *state_m = &motor->m_motor_state;
	volatile mc_configuration *conf_now = motor->m_conf;

	// 取当前相位角的 sin/cos 预计算值（由上级代码 utils_fast_sincos_better 计算并存储）
	// 后续 Park/逆 Park 变换需要用到
	float s = state_m->phase_sin; // sin(θ_e)
	float c = state_m->phase_cos; // cos(θ_e)

	// 计算当前电气转速的绝对值（RPM），用于判断是否满足 HFI 使用条件（低速才注入）
	float abs_rpm = fabsf(RADPS2RPM_f(motor->m_speed_est_fast));

	// --------------------------------------------------------------------------
	// 1a. 判断是否启用高频注入（HFI）传感模式
	// --------------------------------------------------------------------------
	// HFI 仅在以下全部条件同时满足时才激活：
	//   ① 传感器模式为 HFI_V1～V5 之一，或 HFI_START 且有足够 iq 目标
	//   ② 当前不处于相位覆盖模式（m_phase_override）
	//   ③ 当前转速低于 foc_sl_erpm_hfi 的 1.5 倍（冷启动）或 1.8 倍（HFI 运行中迟滞）
	// m_cc_was_hfi 上一周期是否在做 HFI，用于实现转速上限的迟滞（防频繁切换）
	bool do_hfi = (conf_now->foc_sensor_mode == FOC_SENSOR_MODE_HFI ||
				   conf_now->foc_sensor_mode == FOC_SENSOR_MODE_HFI_V2 ||
				   conf_now->foc_sensor_mode == FOC_SENSOR_MODE_HFI_V3 ||
				   conf_now->foc_sensor_mode == FOC_SENSOR_MODE_HFI_V4 ||
				   conf_now->foc_sensor_mode == FOC_SENSOR_MODE_HFI_V5 ||
				   (conf_now->foc_sensor_mode == FOC_SENSOR_MODE_HFI_START &&
					motor->m_control_mode != CONTROL_MODE_CURRENT_BRAKE &&
					fabsf(state_m->iq_target) > conf_now->cc_min_current)) &&
				  !motor->m_phase_override &&
				  abs_rpm < (conf_now->foc_sl_erpm_hfi * (motor->m_cc_was_hfi ? 1.8 : 1.5));

	// --------------------------------------------------------------------------
	// 1b. HFI 极性估算完成标志
	// --------------------------------------------------------------------------
	// est_done_cnt 记录已完成极性估算的样本数；
	// 达到 foc_hfi_start_samples 后认为 d 轴正方向已确定，可以输出转矩电流
	bool hfi_est_done = motor->m_hfi.est_done_cnt >= conf_now->foc_hfi_start_samples;

	// 在 HFI 极性估算完成之前，禁止 q 轴电流（防止因极性判断错误导致转矩反向）
	// Only allow Q axis current after the HFI ambiguity is resolved. This causes
	// a short delay when starting.
	if (do_hfi && !hfi_est_done)
	{
		// 极性尚未确定，q 轴目标电流置零，只做 d 轴磁极估算注入
		state_m->iq_target = 0.0;
	}
	else if (conf_now->foc_sensor_mode == FOC_SENSOR_MODE_HFI_START)
	{
		// HFI_START 模式下极性已确定，本周期不再做 HFI 注入，改用观测器跟踪
		do_hfi = false;
	}

	// --------------------------------------------------------------------------
	// 1c. 确定本周期实际使用的 HFI 算法版本
	// --------------------------------------------------------------------------
	// 通常直接使用配置值；但极性估算阶段根据 foc_hfi_amb_mode 可能强制使用不同算法：
	//   FOC_AMB_MODE_SIX_VECTOR  → 使用 HFI V1（六矢量模式，精度高但速度慢）
	//   否则                     → 使用 HFI V5（快速极性估算）
	mc_foc_sensor_mode hfi_to_use = conf_now->foc_sensor_mode;

	if (!hfi_est_done)
	{
		if (conf_now->foc_hfi_amb_mode == FOC_AMB_MODE_SIX_VECTOR)
		{
			hfi_to_use = FOC_SENSOR_MODE_HFI; // 六矢量模式
		}
		else
		{
			hfi_to_use = FOC_SENSOR_MODE_HFI_V5; // 快速 V5 估算
		}
	}

	// 记录本周期是否执行了 HFI，供下一周期计算迟滞阈值
	motor->m_cc_was_hfi = do_hfi;

	// --------------------------------------------------------------------------
	// 1d. 计算并限制最大占空比
	// --------------------------------------------------------------------------
	// state_m->max_duty 由外层根据实际工况（速度限制、电压限制等）动态写入，
	// 这里取绝对值并再次截断到 [0, l_max_duty]，保证后续电压矢量计算不越界
	float max_duty = fabsf(state_m->max_duty);
	utils_truncate_number(&max_duty, 0.0, conf_now->l_max_duty);

	// =========================================================================
	// 步骤 2：Park 变换（定子静止坐标系 αβ → 转子旋转坐标系 dq）
	// =========================================================================
	// 公式（正变换）：
	//   id =  cos(θ_e) × i_alpha + sin(θ_e) × i_beta
	//   iq = -sin(θ_e) × i_alpha + cos(θ_e) × i_beta
	// 其中 θ_e 是估算的电气角（由观测器/编码器/霍尔提供）
	// 变换后 id 为励磁电流分量（影响磁通），iq 为转矩电流分量（影响转矩）
	// Park transform: transforms the currents from stator to the rotor reference frame
	state_m->id = c * state_m->i_alpha + s * state_m->i_beta;
	state_m->iq = c * state_m->i_beta - s * state_m->i_alpha;

	// =========================================================================
	// 步骤 3：dq 电流低通滤波（供慢速路径使用，不参与本周期反馈）
	// =========================================================================
	// id_filter / iq_filter 是一阶 IIR 低通滤波值，时间常数由 foc_current_filter_const 决定。
	// 用途：解耦前馈计算、MTPA 计算、过流软保护等对时延不敏感的场合。
	// 注意：反馈控制路径使用的是未滤波的 id/iq，以保证控制带宽。
	// Low passed currents are used for less time critical parts, not for the feedback
	UTILS_LP_FAST(state_m->id_filter, state_m->id, conf_now->foc_current_filter_const);
	UTILS_LP_FAST(state_m->iq_filter, state_m->iq, conf_now->foc_current_filter_const);

	// =========================================================================
	// 步骤 4：d 轴 PI 增益动态缩放（d_gain_scale）
	// =========================================================================
	// 问题背景：当电机运行在高调制深度（duty_now 接近 max_duty）时，
	// 电压裕量很小，d 轴 PI 输出容易与 q 轴争夺有限的电压空间，
	// 反复饱和/恢复会引起 d 轴电流振荡。
	// 解决方案：当归一化调制深度 max_mod_norm 超过 foc_d_gain_scale_start 时，
	// 逐渐将 d 轴增益从 1.0 降至 foc_d_gain_scale_max_mod（最小增益下限），
	// 牺牲一点 d 轴响应速度换取系统稳定性。
	float d_gain_scale = 1.0;					 // 默认 d 轴增益缩放系数为 1.0（不缩放）
	if (conf_now->foc_d_gain_scale_start < 0.99) // 配置了增益缩放才激活
	{
		// max_mod_norm = |duty_now / max_duty|，归一化的调制深度（0~1）
		float max_mod_norm = fabsf(state_m->duty_now / max_duty);
		if (max_duty < 0.01)
		{
			// max_duty 极小时归一化无意义，直接设为 1.0（最大调制深度）
			max_mod_norm = 1.0;
		}
		if (max_mod_norm > conf_now->foc_d_gain_scale_start)
		{
			// 调制深度超过缩放起始阈值：线性插值缩放系数
			// max_mod_norm 从 foc_d_gain_scale_start 到 1.0，
			// d_gain_scale 从 1.0 线性降到 foc_d_gain_scale_max_mod
			d_gain_scale = utils_map(max_mod_norm, conf_now->foc_d_gain_scale_start, 1.0,
									 1.0, conf_now->foc_d_gain_scale_max_mod);
			// 确保不低于最小增益下限（foc_d_gain_scale_max_mod），防止 d 轴响应完全消失
			if (d_gain_scale < conf_now->foc_d_gain_scale_max_mod)
			{
				d_gain_scale = conf_now->foc_d_gain_scale_max_mod;
			}
		}
	}

	// =========================================================================
	// 步骤 5：计算 dq 轴电流误差
	// =========================================================================
	// Ierr_d = id_target - id：d 轴（励磁/弱磁）电流误差
	// Ierr_q = iq_target - iq：q 轴（转矩）电流误差
	// 这两个误差是 PI 控制器的输入
	float Ierr_d = state_m->id_target - state_m->id;
	float Ierr_q = state_m->iq_target - state_m->iq;

	// =========================================================================
	// 步骤 6：PI 电流控制器（积分项更新 + 比例+积分输出 vd/vq）
	// =========================================================================

	// 6a. 温度补偿：电阻随温度升高而增大，ki 也应同比增大以维持带宽不变
	//     foc_temp_comp 为 true 时使用 timer_update 中计算好的温补 ki
	float ki = conf_now->foc_current_ki;
	if (conf_now->foc_temp_comp)
	{
		ki = motor->m_current_ki_temp_comp; // 已在 timer_update 中按铜温度系数补偿
	}

	// 6b. 积分项更新（欧拉前向积分）
	//     vd_int += Ierr_d × ki × d_gain_scale × dt
	//     vq_int += Ierr_q × ki × dt
	//     d 轴积分使用 d_gain_scale，q 轴不缩放（q 轴带宽需要保持）
	state_m->vd_int += Ierr_d * (ki * d_gain_scale * dt);
	state_m->vq_int += Ierr_q * (ki * dt);

	// 6c. 比例+积分输出（PI 输出）
	//     vd = vd_int + Kp × d_gain_scale × Ierr_d
	//     vq = vq_int + Kp             × Ierr_q
	// 这是标准 PI：无 D 项，因为 PMSM 电流环的被控对象是一阶系统（传递函数 1/(Ls+R)），
	// 不需要微分项就已经具有足够的相位裕量。
	// Feedback (PI controller). No D action needed because the plant is a first order system (tf = 1/(Ls+R))
	state_m->vd = state_m->vd_int + Ierr_d * conf_now->foc_current_kp * d_gain_scale;
	state_m->vq = state_m->vq_int + Ierr_q * conf_now->foc_current_kp;

	// =========================================================================
	// 步骤 7：前馈解耦补偿（消除 PMSM dq 方程中的交叉耦合与反电动势）
	// =========================================================================
	// PMSM 完整电压方程（见 MathWorks PMSM 文档）：
	//   vd = Rs×id + Ld×did/dt - ωe×Lq×iq           （d 轴：受 q 轴电流耦合）
	//   vq = Rs×iq + Lq×diq/dt + ωe×Ld×id + ωe×ψm   （q 轴：受 d 轴电流耦合 + 反电动势）
	//
	// 纯 PI 控制器只处理误差，无法主动消除耦合项和反电动势项，导致动态响应时 d/q 互相干扰。
	// 前馈解耦通过在 PI 输出上叠加这些已知项的补偿量，使 d/q 轴真正独立控制。
	//
	// dec_vd  = ωe × Lq × iq   （从 vd 中减去，对应 PMSM 方程中的 -ωe×Lq×iq）
	// dec_vq  = ωe × Ld × id   （加到 vq 中，对应 +ωe×Ld×id）
	// dec_bemf = ωe × ψm        （加到 vq 中，对应 +ωe×ψm 反电动势）
	// Decoupling. Using feedforward this compensates for the fact that the equations of a PMSM
	// are not really decoupled (the d axis current has impact on q axis voltage and visa-versa):
	//      Resistance  Inductance   Cross terms   Back-EMF   (see www.mathworks.com/help/physmod/sps/ref/pmsm.html)
	// vd = Rs*id   +   Ld*did/dt −  ωe*iq*Lq
	// vq = Rs*iq   +   Lq*diq/dt +  ωe*id*Ld     + ωe*ψm
	float dec_vd = 0.0;	  // d 轴解耦补偿量（初始为 0）
	float dec_vq = 0.0;	  // q 轴交叉耦合补偿量（初始为 0）
	float dec_bemf = 0.0; // q 轴反电动势前馈补偿量（初始为 0）

	// 仅在非手刹等特殊控制模式下，且解耦未被禁用时才计算
	if (motor->m_control_mode < CONTROL_MODE_HANDBRAKE && conf_now->foc_cc_decoupling != FOC_CC_DECOUPLING_DISABLED)
	{
		switch (conf_now->foc_cc_decoupling)
		{
		case FOC_CC_DECOUPLING_CROSS:
			// 仅交叉耦合补偿（无反电动势前馈），适合低速或反电动势极小场合
			dec_vd = state_m->iq_filter * motor->m_speed_est_fast * motor->p_lq; // m_speed_est_fast is ωe in [rad/s]
			// dec_vd = ωe × Lq × iq_filter（注：p_lq = Lq，已在初始化时计算）
			dec_vq = state_m->id_filter * motor->m_speed_est_fast * motor->p_ld;
			// dec_vq = ωe × Ld × id_filter
			break;

		case FOC_CC_DECOUPLING_BEMF:
			// 仅反电动势前馈（无交叉耦合），适合高速场合的 q 轴电压补偿
			dec_bemf = motor->m_speed_est_fast * conf_now->foc_motor_flux_linkage;
			// dec_bemf = ωe × ψm（电气角速度 × 磁链）
			break;

		case FOC_CC_DECOUPLING_CROSS_BEMF:
			// 完整解耦：交叉耦合 + 反电动势前馈（推荐用于高性能场合）
			dec_vd = state_m->iq_filter * motor->m_speed_est_fast * motor->p_lq;
			dec_vq = state_m->id_filter * motor->m_speed_est_fast * motor->p_ld;
			dec_bemf = motor->m_speed_est_fast * conf_now->foc_motor_flux_linkage;
			break;

		default:
			break;
		}
	}

	// 将解耦量叠加到 PI 输出上
	// vd：减去 d 轴耦合项（PMSM 方程中 -ωe×Lq×iq 对应负号）
	state_m->vd -= dec_vd; // Negative sign as in the PMSM equations
	// vq：加上 q 轴耦合项和反电动势前馈
	state_m->vq += dec_vq + dec_bemf;

	// =========================================================================
	// 步骤 8：电压矢量饱和与积分防饱和（Saturation & Anti-Windup）
	// =========================================================================

	// 8a. 计算电压空间矢量的最大允许幅值（不过调制时）
	//     在 SVM 的线性调制区，电压圆半径 = (1/√3) × v_bus
	//     乘以 max_duty 和 foc_overmod_factor（过调制因子，>1 时允许部分过调制）
	//     foc_overmod_factor 典型值 1.0，过调制时可设为 1.05~1.15
	// Calculate the max length of the voltage space vector without overmodulation.
	// Is simply 1/sqrt(3) * v_bus. See https://microchipdeveloper.com/mct5001:start. Adds margin with max_duty.
	float max_v_mag = ONE_BY_SQRT3 * max_duty * state_m->v_bus * conf_now->foc_overmod_factor;

	// 8b. d 轴电压饱和（d 轴优先）
	//     d 轴控制弱磁电流，其响应速度直接影响安全性，因此 d 轴优先占用电压裕量
	// Saturation and anti-windup. Notice that the d-axis has priority as it controls field
	// weakening and the efficiency.
	// float vd_presat = state_m->vd;
	utils_truncate_number_abs((float *)&state_m->vd, max_v_mag);	 // |vd| ≤ max_v_mag
	utils_truncate_number_abs((float *)&state_m->vd_int, max_v_mag); // 同步限制积分项（anti-windup）
	// Previously, the below line removed a large amount of voltage from the integrator, proportional to the overshoot from any noise and the Kp term.
	// It is possible (likely even!) that a better implementation exists, than simple truncation, to max_v_mag, perhaps related to applying the Ki term to the integral truncation.
	// state_m->vd_int += (state_m->vd - vd_presat);

	// 8c. q 轴最大允许电压 = 剩余电压矢量半径（去掉 vd 占用的部分）
	//     勾股定理：max_vq = sqrt(max_v_mag^2 - vd^2)
	//     保证 (vd, vq) 合矢量不超出电压圆
	float max_vq = sqrtf(SQ(max_v_mag) - SQ(state_m->vd));
	// float vq_presat = state_m->vq;
	utils_truncate_number_abs((float *)&state_m->vq, max_vq);	  // |vq| ≤ max_vq
	utils_truncate_number_abs((float *)&state_m->vq_int, max_vq); // 同步限制 q 轴积分（anti-windup）

	// state_m->vq_int += (state_m->vq - vq_presat);

	// 8d. 最后再做一次矢量饱和，确保 sqrt(vd^2 + vq^2) ≤ max_v_mag
	//     这是在 8b/8c 分轴截断之后的兜底处理，防止极端情况下合矢量仍超圆
	utils_saturate_vector_2d((float *)&state_m->vd, (float *)&state_m->vq, max_v_mag);

	// =========================================================================
	// 步骤 9：电压归一化为调制量 mod_d / mod_q
	// =========================================================================
	// mod_d 和 mod_q 是归一化到 ±1 的调制量，其中 1.0 对应电压 = (2/3)×v_bus
	//     voltage_normalize = 1 / (2/3 × v_bus) = 1.5 / v_bus
	// 注意：此归一化包含过调制能力，因此 |mod_d| 或 |mod_q| 可能短暂超过 1/√3 ≈ 0.577
	// mod_d and mod_q are normalized such that 1 corresponds to the max possible voltage:
	//    voltage_normalize = 1/(2/3*V_bus)
	// This includes overmodulation and therefore cannot be made in any direction.
	// Note that this scaling is different from max_v_mag, which is without over modulation.
	const float voltage_normalize = 1.5 / state_m->v_bus;
	state_m->mod_d = state_m->vd * voltage_normalize; // d 轴归一化调制量
	state_m->mod_q = state_m->vq * voltage_normalize; // q 轴归一化调制量

	// mod_q_filter：q 轴调制量的慢速滤波值（用于外部监测，不影响控制）
	UTILS_NAN_ZERO(state_m->mod_q_filter); // 防止 NaN 污染滤波器
	UTILS_LP_FAST(state_m->mod_q_filter, state_m->mod_q, 0.2);

	// =========================================================================
	// 步骤 10：计算母线电流与相电流幅值
	// =========================================================================
	// TODO: Have a look at this?
#ifdef HW_HAS_INPUT_CURRENT_SENSOR
	// 有独立母线电流传感器时直接采样（精度更高）
	state_m->i_bus = GET_INPUT_CURRENT();
#else
	// 无母线传感器时通过 αβ 框架下的功率等效估算：
	//   P_input ≈ v_α × i_α + v_β × i_β ≈ mod_α × i_α + mod_β × i_β（母线归一化）
	//   i_bus ≈ mod_alpha_measured × i_alpha + mod_beta_measured × i_beta
	// mod_alpha/beta_measured 是经过死区补偿后的实际调制量（由 update_valpha_vbeta 计算）
	state_m->i_bus = state_m->mod_alpha_measured * state_m->i_alpha + state_m->mod_beta_measured * state_m->i_beta;
	// TODO: Also calculate motor power based on v_alpha, v_beta, i_alpha and i_beta. This is much more accurate
	// with phase filters than using the modulation and bus current.
#endif
	// i_abs = 电流矢量幅值 = sqrt(id^2 + iq^2)（瞬时值，用于过流保护）
	state_m->i_abs = NORM2_f(state_m->id, state_m->iq);
	// i_abs_filter = 滤波后的电流幅值（用于平滑的过流告警和统计）
	state_m->i_abs_filter = NORM2_f(state_m->id_filter, state_m->iq_filter);

	// =========================================================================
	// 步骤 11：逆 Park 变换（旋转坐标系 dq → 静止坐标系 αβ）
	// =========================================================================
	// 公式（逆变换）：
	//   mod_alpha = cos(θ_e) × mod_d - sin(θ_e) × mod_q
	//   mod_beta  = cos(θ_e) × mod_q + sin(θ_e) × mod_d
	// 结果存入 mod_alpha_raw / mod_beta_raw，后续送给 SVM 生成 PWM 占空比
	// Inverse Park transform: transforms the (normalized) voltages from the rotor reference frame to the stator frame
	state_m->mod_alpha_raw = c * state_m->mod_d - s * state_m->mod_q;
	state_m->mod_beta_raw = c * state_m->mod_q + s * state_m->mod_d;

	// =========================================================================
	// 步骤 12：更新 v_alpha/v_beta（含死区补偿的实际相电压估算）
	// =========================================================================
	// update_valpha_vbeta 从 ADC 采样的相对地电压（Va/Vb/Vc）计算 v_alpha/v_beta，
	// 并根据电流方向和死区时间对调制量进行补偿，消除死区引入的电压畸变。
	// 补偿后的 v_alpha/v_beta 用于观测器更新（更准确的电压输入）。
	update_valpha_vbeta(motor, state_m->mod_alpha_raw, state_m->mod_beta_raw);

	// =========================================================================
	// 步骤 13：用死区补偿后的 v_alpha/v_beta 反算 vd/vq（供观测器与监测使用）
	// =========================================================================
	// 这里的 vd/vq 不用于 PWM 输出，而是将经死区补偿的 v_alpha/v_beta 重新旋转回
	// dq 坐标系，得到更真实的 d/q 轴电压，供观测器使用（提高估算准确性）。
	// Dead time compensated values for vd and vq. Note that these are not used to control the switching times.
	state_m->vd = c * motor->m_motor_state.v_alpha + s * motor->m_motor_state.v_beta; // vd = cos×v_α + sin×v_β
	state_m->vq = c * motor->m_motor_state.v_beta - s * motor->m_motor_state.v_alpha; // vq = cos×v_β - sin×v_α

	// =========================================================================
	// 步骤 14：电机音频注入（让电机"发声"的功能模块）
	// =========================================================================
	// VESC 支持通过向 q 轴（或任意方向）叠加周期性电压调制，
	// 使定子电流产生音频频率的振荡，从而驱动电机磁场产生声音。
	// 共两种模式：
	//   MC_AUDIO_TABLE   - 基于用户定义的波形表（支持多通道叠加）
	//   MC_AUDIO_SAMPLED - 基于外部 PCM 样本流（类似 DAC 播放）
	mc_audio_state *audio = &motor->m_audio;
	switch (audio->mode)
	{
	case MC_AUDIO_TABLE:
	{
		// -------------------------------------------------------------------
		// 14a. 波形表音频模式（MC_AUDIO_TABLE）
		// -------------------------------------------------------------------
		// 最多支持 MC_AUDIO_CHANNELS 个独立音频通道，每个通道有：
		//   table[]      — 用户定义的一个周期波形样本（归一化到 ±1）
		//   table_freq   — 播放频率（Hz）
		//   table_voltage — 注入幅值（V）
		//   table_pos[]  — 当前播放位置（浮点索引，每周期递进 table_len × freq × dt）
		float output = 0.0; // 各通道叠加后的总注入量

		for (int i = 0; i < MC_AUDIO_CHANNELS; i++)
		{
			float volts = audio->table_voltage[i]; // 此通道的注入幅值（V）
			// 推进播放位置：每个控制周期前进 table_len × freq × dt 个样本
			audio->table_pos[i] += (float)audio->table_len[i] * audio->table_freq[i] * dt;
			// 循环播放：位置超出表长时回绕
			if (audio->table_pos[i] >= audio->table_len[i])
			{
				audio->table_pos[i] -= (float)audio->table_len[i];
			}

			if (volts > 0.01) // 该通道有效才叠加
			{
				// 线性插值取当前样本值（整数截断，无插值 - 速度快）
				int index = floorf(audio->table_pos[i]);
				// 加权叠加：样本值（±1）× 注入幅值
				output += audio->table[i][index] * volts;
			}
		}

		// 将叠加后的合并电压注入 q 轴方向（q 轴方向电流变化产生的力矩使电机发声）
		// q 轴方向在静止坐标系下为 (-sin(θ), cos(θ))，即 (-s, c)
		// Inject voltage along q-axis as that gives the most volume
		output *= voltage_normalize;		   // 转换为归一化调制量（÷ (2/3)×v_bus）
		state_m->mod_alpha_raw += -s * output; // α 分量 += -sin(θ) × output
		state_m->mod_beta_raw += c * output;   // β 分量 +=  cos(θ) × output
		// 最终饱和，确保合矢量不超出 SVM 线性区（SQRT3_BY_2 × 0.95 留 5% 裕量）
		utils_saturate_vector_2d((float *)&state_m->mod_alpha_raw, (float *)&state_m->mod_beta_raw, SQRT3_BY_2 * 0.95);
	}
	break;

	case MC_AUDIO_SAMPLED:
	{
		// -------------------------------------------------------------------
		// 14b. PCM 样本流音频模式（MC_AUDIO_SAMPLED）
		// -------------------------------------------------------------------
		// 从双缓冲表（sample_table[0/1]）中读取 int8 样本，
		// 以 sample_freq 的速率连续播放，实现近乎任意的音频输出。
		const int8_t *table = audio->sample_table[audio->sample_table_now];

		// 安全检查：表指针或填充标志无效时跳出
		if (!table || !audio->sample_table_filled[audio->sample_table_now])
		{
			break;
		}

		// 取当前样本：int8 归一化到 ±1.0，再乘以注入电压幅值
		float sample = (float)table[(int)floorf(audio->sample_pos)] / 128.0 * audio->sample_voltage;

		// 推进播放位置（以样本为单位）：每个控制周期前进 dt × sample_freq 个样本
		audio->sample_pos += dt * audio->sample_freq;
		// 当前缓冲区播放完毕：标记已消费，切换到另一个缓冲区（乒乓缓冲）
		if (floorf(audio->sample_pos) >= audio->sample_table_len[audio->sample_table_now])
		{
			audio->sample_pos -= audio->sample_table_len[audio->sample_table_now];
			audio->sample_table_filled[audio->sample_table_now] = false; // 标记已消费
			audio->sample_table_now++;
			if (audio->sample_table_now > 1)
			{
				audio->sample_table_now = 0; // 回绕到缓冲区 0
			}
		}

		// 将 PCM 样本沿 q 轴方向注入（与 TABLE 模式相同的方向选择）
		state_m->mod_alpha_raw += -s * sample; // α 分量注入
		state_m->mod_beta_raw += c * sample;   // β 分量注入
		utils_saturate_vector_2d((float *)&state_m->mod_alpha_raw, (float *)&state_m->mod_beta_raw, SQRT3_BY_2 * 0.95);
	}
	break;

	default:
		break;
	}

	// =========================================================================
	// 步骤 15：HFI 高频注入（High Frequency Injection）
	// =========================================================================
	// HFI 原理：向定子注入高频交变电压，利用 IPMSM 的凸极性（Ld ≠ Lq）导致的
	// 电感各向异性，通过检测高频电流响应的差异来估算 d 轴方向（转子磁极方向）。
	// 适用场合：低速/零速下观测器无法工作时，用 HFI 取代观测器做位置估算。
	//
	// 支持多种 HFI 算法版本：
	//   HFI V1（原始）       — 旋转注入，用 FFT 分析谐波，精度高但计算量大
	//   HFI V2/V3            — 交替方向注入（±45° 旋转），更快的极性跟踪
	//   HFI V4/V5            — 双轴差分注入（d/q 轴分离采样），最新改进版
	//   HFI_START            — 仅在起动瞬间用 HFI 确定极性，之后切回观测器
	// HFI
	if (do_hfi)
	{
		// ---------------------------------------------------------------------
		// 15a. 关闭电流滤波器（HFI 需要高带宽电流采样，不能被低通滤波器模糊）
		// ---------------------------------------------------------------------
#ifdef HW_HAS_DUAL_MOTORS
		if (motor == &m_motor_2)
		{
			CURRENT_FILTER_OFF_M2(); // 双电机：关闭电机 2 的电流滤波器
		}
		else
		{
			CURRENT_FILTER_OFF(); // 双电机：关闭电机 1 的电流滤波器
		}
#else
		CURRENT_FILTER_OFF(); // 单电机：关闭电流滤波器
#endif

		// ---------------------------------------------------------------------
		// 15b. 保存基础调制量（HFI 注入叠加在此基础之上）
		// ---------------------------------------------------------------------
		// mod_alpha/beta_v7 是在"V7 矢量时刻"（上桥全开）采样对应的调制量
		// mod_alpha/beta_v0 是在"V0 矢量时刻"（下桥全开）采样对应的调制量（仅相位分流使用）
		float mod_alpha_v7 = state_m->mod_alpha_raw;
		float mod_beta_v7 = state_m->mod_beta_raw;

#ifdef HW_HAS_PHASE_SHUNTS
		// 相位电流分流（三相分流）支持分别在 V0/V7 时刻采样
		float mod_alpha_v0 = state_m->mod_alpha_raw;
		float mod_beta_v0 = state_m->mod_beta_raw;
#endif

		// ---------------------------------------------------------------------
		// 15c. 确定本周期的 HFI 注入电压幅值
		// ---------------------------------------------------------------------
		// 极性估算阶段使用较大的起动电压（foc_hfi_voltage_start）以获得足够的信噪比；
		// 估算完成后根据实际 iq 电流插值调整注入幅值（iq 大时磁饱和增大，需要更大电压）
		float hfi_voltage;
		if (motor->m_hfi.est_done_cnt < conf_now->foc_hfi_start_samples)
		{
			// 极性估算阶段：使用固定的起动注入电压
			hfi_voltage = conf_now->foc_hfi_voltage_start;
		}
		else
		{
			// 正常运行阶段：随 |iq| 增大而增大注入电压（补偿磁饱和导致的电感下降）
			// |iq| 从 0 到 l_current_max，注入电压从 foc_hfi_voltage_run 到 foc_hfi_voltage_max
			hfi_voltage = utils_map(fabsf(state_m->iq), -0.01, conf_now->l_current_max,
									conf_now->foc_hfi_voltage_run, conf_now->foc_hfi_voltage_max);
		}

		// 安全限制：注入电压不超过当前可用电压裕量（避免因 HFI 导致电压过饱和）
		// 可用裕量 = v_bus × (1 - |duty_now|) × SQRT3_BY_2 × (2/3) × 0.95
		utils_truncate_number_abs(&hfi_voltage, state_m->v_bus * (1.0 - fabsf(state_m->duty_now)) * SQRT3_BY_2 * (2.0 / 3.0) * 0.95);

		// =====================================================================
		// HFI V4 / V5 算法：双轴差分采样（正/负 d 轴脉冲交替注入）
		// =====================================================================
		// 原理：每两个控制周期构成一对采样：
		//   奇数周期（is_samp_n = false）：沿 +d 方向注入一个 HFI 脉冲
		//   偶数周期（is_samp_n = true） ：沿 -d 方向注入，并计算两次采样的差分
		// 差分 di = i_q(+) - i_q(-) 正比于 1/Ld - 1/Lq，用于估算 d 轴位置
		if (hfi_to_use == FOC_SENSOR_MODE_HFI_V4 || hfi_to_use == FOC_SENSOR_MODE_HFI_V5)
		{
			if (motor->m_hfi.is_samp_n) // 采样周期（负脉冲周期，读取差分）
			{
				// 采样当前 q 轴和 d 轴电流分量（用上一周期有偏置的样本）
				float sample_now = c * motor->m_i_beta_sample_with_offset - s * motor->m_i_alpha_sample_with_offset; // iq 分量
				float sample_d = s * motor->m_i_beta_sample_with_offset + c * motor->m_i_alpha_sample_with_offset;	 // id 分量
				// 计算正负脉冲间的电流差分（体现电感各向异性）
				float di = (motor->m_hfi.prev_sample - sample_now);	  // iq 差分
				float di_d = (motor->m_hfi.prev_sample_d - sample_d); // id 差分
				// 累积到 HFI 缓冲（用于后续阶跃响应分析）
				motor->m_hfi.buffer[motor->m_hfi.ind] += di_d;
				motor->m_hfi.buffer[motor->m_hfi.ind + 1] += 1.0; // 累积样本计数
				motor->m_hfi.ready = true;						  // 本批次数据已就绪

				if (!motor->m_using_encoder)
				{
					// 无编码器时：从观测器获取角度初值，用双积分器跟踪电气速度
					motor->m_hfi.double_integrator = -motor->m_speed_est_fast;
					motor->m_hfi.angle = motor->m_phase_now_observer;
				}
				else
				{
					// 使用编码器时：通过 foc_hfi_adjust_angle 更新 HFI 角度估算
					// di × f_zv / (hfi_voltage × 1/ΔL) = 相位误差（rad）
					float hfi_dt = dt * 2.0;
#ifdef HW_HAS_PHASE_SHUNTS
					if (conf_now->foc_control_sample_mode != FOC_CONTROL_SAMPLE_MODE_V0_V7 && hfi_to_use == FOC_SENSOR_MODE_HFI_V4)
					{
						hfi_dt = dt; // V4 非 V0_V7 模式时 dt 不需要加倍
					}
#endif
					foc_hfi_adjust_angle(
						(di * conf_now->foc_f_zv) / (hfi_voltage * motor->p_inv_ld_lq),
						motor, hfi_dt);
				}

#ifdef HW_HAS_PHASE_SHUNTS
				if (conf_now->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7 || hfi_to_use == FOC_SENSOR_MODE_HFI_V5)
				{
					// V0_V7 采样或 V5 模式：注入负脉冲到 V7 矢量时刻的调制量
					mod_alpha_v7 -= hfi_voltage * c * voltage_normalize; // α 分量 -= cos(θ) × U_hfi（归一化）
					mod_beta_v7 -= hfi_voltage * s * voltage_normalize;	 // β 分量 -= sin(θ) × U_hfi
				}
				else
				{
					// 其他模式（V0 采样）：利用 V0/V7 分离注入，实现在同一 PWM 周期内完成采样
					motor->m_hfi.prev_sample = c * motor->m_i_alpha_sample_next +
											   (-s) * motor->m_i_beta_sample_next; // 保存下一 V0 时刻的预期样本
					// 实际上是 c × i_beta_next 和 s 的组合（见完整代码）
					motor->m_hfi.prev_sample = c * motor->m_i_beta_sample_next - s * motor->m_i_alpha_sample_next;
					motor->m_hfi.prev_sample_d = s * motor->m_i_beta_sample_next + c * motor->m_i_alpha_sample_next;

					// V0 时刻注入负脉冲
					mod_alpha_v0 -= hfi_voltage * c * voltage_normalize;
					mod_beta_v0 -= hfi_voltage * s * voltage_normalize;

					// V7 时刻注入正脉冲（与 V0 極性相反，形成差分对）
					mod_alpha_v7 += hfi_voltage * c * voltage_normalize;
					mod_beta_v7 += hfi_voltage * s * voltage_normalize;

					motor->m_hfi.is_samp_n = !motor->m_hfi.is_samp_n; // 翻转采样标志
					motor->m_i_alpha_beta_has_offset = true;		  // 告知下周期有预读偏置样本
				}
#else
				// 无相位分流：统一注入负脉冲到 V7 时刻
				mod_alpha_v7 -= hfi_voltage * c * voltage_normalize;
				mod_beta_v7 -= hfi_voltage * s * voltage_normalize;
#endif
			}
			else // 注入周期（正脉冲周期，保存电流基准）
			{
				// 保存注入前的 q 轴和 d 轴电流（作为差分计算的基准）
				motor->m_hfi.prev_sample = c * state_m->i_beta - s * state_m->i_alpha;	 // iq 基准
				motor->m_hfi.prev_sample_d = s * state_m->i_beta + c * state_m->i_alpha; // id 基准
				// 注入 +d 方向的正脉冲
				mod_alpha_v7 += hfi_voltage * c * voltage_normalize;
				mod_beta_v7 += hfi_voltage * s * voltage_normalize;
			}
		}
		// =====================================================================
		// HFI V2 / V3 算法：旋转 ±45° 交替注入（基于符号检测的快速极性跟踪）
		// =====================================================================
		// 原理：在当前估算 d 轴方向基础上旋转 +45° 或 -45° 注入脉冲，
		// 利用凸极性引起的电感差异，通过测量采样电流与预期值的偏差调整角度估算。
		// 采样方向由 sign_last_sample（iq_target 的符号）决定，实现方向感知的极性跟踪。
		else if (hfi_to_use == FOC_SENSOR_MODE_HFI_V2 || hfi_to_use == FOC_SENSOR_MODE_HFI_V3)
		{
			if (motor->m_hfi.is_samp_n) // 采样周期
			{
				// 记录 iq 目标的符号（判断正转/反转，影响注入方向选择）
				if (fabsf(state_m->iq_target) > conf_now->foc_hfi_hyst) // 超过迟滞阈值才更新
				{
					motor->m_hfi.sign_last_sample = SIGN(state_m->iq_target);
				}

				// 计算沿 HFI 注入方向（cos_last, sin_last）的电流分量
				float sample_now = motor->m_hfi.cos_last * motor->m_i_alpha_sample_with_offset +
								   motor->m_hfi.sin_last * motor->m_i_beta_sample_with_offset;
				// 差分：本次采样与上次基准的差值，正比于 1/L 的差异
				float di = (sample_now - motor->m_hfi.prev_sample);
				motor->m_hfi.ready = true;

				if (!motor->m_using_encoder)
				{
					// 无编码器：从观测器获取角度初值
					motor->m_hfi.double_integrator = -motor->m_speed_est_fast;
					motor->m_hfi.angle = motor->m_phase_now_observer;
				}
				else
				{
					float hfi_dt = dt * 2.0;
#ifdef HW_HAS_PHASE_SHUNTS
					if (conf_now->foc_control_sample_mode != FOC_CONTROL_SAMPLE_MODE_V0_V7 && hfi_to_use == FOC_SENSOR_MODE_HFI_V2)
					{
						hfi_dt = dt;
					}
#endif
					// 计算角度修正量：考虑 sign_last_sample 保证方向感知
					// 公式：sign × (f_zv × di / U_hfi - 均值偏移补偿) / ΔInv_L
					foc_hfi_adjust_angle(
						motor->m_hfi.sign_last_sample * ((conf_now->foc_f_zv * di) / hfi_voltage - motor->p_v2_v3_inv_avg_half) / motor->p_inv_ld_lq,
						motor, hfi_dt);
				}

				// 更新旋转矩阵（预计算下一次注入方向）
				// 根据 iq 目标符号选择旋转方向（+45° 或 -45°）
				// Use precomputed rotation matrix
				if (motor->m_hfi.sign_last_sample > 0)
				{
					// 正转：注入方向旋转 +45°
					// sin(θ + 45°) = (sin(θ) + cos(θ)) / √2
					// cos(θ + 45°) = (cos(θ) - sin(θ)) / √2
					motor->m_hfi.sin_last = ONE_BY_SQRT2 * (c + s);
					motor->m_hfi.cos_last = ONE_BY_SQRT2 * (c - s);
				}
				else
				{
					// 反转：注入方向旋转 -45°
					// sin(θ - 45°) = (sin(θ) - cos(θ)) / √2
					// cos(θ - 45°) = (cos(θ) + sin(θ)) / √2
					motor->m_hfi.sin_last = ONE_BY_SQRT2 * (-c + s);
					motor->m_hfi.cos_last = ONE_BY_SQRT2 * (c + s);
				}

#ifdef HW_HAS_PHASE_SHUNTS
				if (conf_now->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7 || hfi_to_use == FOC_SENSOR_MODE_HFI_V3)
				{
					// V0_V7 或 V3 模式：注入正脉冲到 V7 时刻
					mod_alpha_v7 += hfi_voltage * motor->m_hfi.cos_last * voltage_normalize;
					mod_beta_v7 += hfi_voltage * motor->m_hfi.sin_last * voltage_normalize;
				}
				else
				{
					// V2 非 V0_V7 模式：V0 正向，V7 负向，形成差分对
					motor->m_hfi.prev_sample = motor->m_hfi.cos_last * motor->m_i_alpha_sample_next +
											   motor->m_hfi.sin_last * motor->m_i_beta_sample_next;

					mod_alpha_v0 += hfi_voltage * motor->m_hfi.cos_last * voltage_normalize;
					mod_beta_v0 += hfi_voltage * motor->m_hfi.sin_last * voltage_normalize;

					mod_alpha_v7 -= hfi_voltage * motor->m_hfi.cos_last * voltage_normalize;
					mod_beta_v7 -= hfi_voltage * motor->m_hfi.sin_last * voltage_normalize;

					motor->m_hfi.is_samp_n = !motor->m_hfi.is_samp_n;
					motor->m_i_alpha_beta_has_offset = true;
				}
#else
				mod_alpha_v7 += hfi_voltage * motor->m_hfi.cos_last * voltage_normalize;
				mod_beta_v7 += hfi_voltage * motor->m_hfi.sin_last * voltage_normalize;
#endif
			}
			else // 注入周期：保存基准并注入负脉冲
			{
				motor->m_hfi.prev_sample = motor->m_hfi.cos_last * state_m->i_alpha + motor->m_hfi.sin_last * state_m->i_beta;
				mod_alpha_v7 -= hfi_voltage * motor->m_hfi.cos_last * voltage_normalize;
				mod_beta_v7 -= hfi_voltage * motor->m_hfi.sin_last * voltage_normalize;
			}
		}
		// =====================================================================
		// HFI V1（原始旋转注入）算法
		// =====================================================================
		// 原理：按照预设的正弦/余弦查找表（32 点采样）依次旋转注入方向，
		// 合 32 次采样构成一个完整的旋转圆，对 di 序列做 FFT 提取基波分量，
		// 从而得到转子 d 轴方向（凸极性最小的方向）。
		else
		{
			if (motor->m_hfi.is_samp_n) // 采样周期
			{
				// 计算当前注入方向上的电流分量（利用查找表提供的 cos/sin）
				float sample_now = (utils_tab_cos_32_1[motor->m_hfi.ind * motor->m_hfi.table_fact] * state_m->i_alpha +
									utils_tab_sin_32_1[motor->m_hfi.ind * motor->m_hfi.table_fact] * state_m->i_beta);
				// 差分：本次采样与上次基准的差值
				float di = (sample_now - motor->m_hfi.prev_sample);

				// 存入采样缓冲（di 序列）
				motor->m_hfi.buffer_current[motor->m_hfi.ind] = di;

				if (di > 0.01)
				{
					// 计算 di 的倒数（归一化为 1/L 的差分量，用于 FFT 分析）
					// Changed to inverse of inductance. This is what is needed for the FFT,
					// not the inductance itself. This is because the measurement has a dc offset,
					// which will leak into other bins when the inverse is takes first.
					motor->m_hfi.buffer[motor->m_hfi.ind] = (conf_now->foc_f_zv * di) / hfi_voltage;
				}

				// 推进注入方向索引（循环 32 步构成一个完整旋转周期）
				motor->m_hfi.ind++;
				if (motor->m_hfi.ind == motor->m_hfi.samples)
				{
					motor->m_hfi.ind = 0;
					motor->m_hfi.ready = true; // 一圈采样完成，可以进行 FFT
				}

				// 注入下一个方向的正脉冲（提前计算好 cos/sin）
				mod_alpha_v7 += hfi_voltage * utils_tab_cos_32_1[motor->m_hfi.ind * motor->m_hfi.table_fact] * voltage_normalize;
				mod_beta_v7 += hfi_voltage * utils_tab_sin_32_1[motor->m_hfi.ind * motor->m_hfi.table_fact] * voltage_normalize;
			}
			else // 注入周期：保存本方向基准并注入负脉冲
			{
				motor->m_hfi.prev_sample = utils_tab_cos_32_1[motor->m_hfi.ind * motor->m_hfi.table_fact] * state_m->i_alpha +
										   utils_tab_sin_32_1[motor->m_hfi.ind * motor->m_hfi.table_fact] * state_m->i_beta;

				mod_alpha_v7 -= hfi_voltage * utils_tab_cos_32_1[motor->m_hfi.ind * motor->m_hfi.table_fact] * voltage_normalize;
				mod_beta_v7 -= hfi_voltage * utils_tab_sin_32_1[motor->m_hfi.ind * motor->m_hfi.table_fact] * voltage_normalize;
			}
		}

		// ---------------------------------------------------------------------
		// 15d. HFI 注入完成：将加了注入量的调制矢量归一化，防止过饱和
		// ---------------------------------------------------------------------
		// 最终调制量不超过 SVM 线性区边界的 95%（预留 5% 裕量给死区补偿）
		utils_saturate_vector_2d(&mod_alpha_v7, &mod_beta_v7, SQRT3_BY_2 * 0.95);
		// 翻转采样/注入标志（每个控制周期交替切换）
		motor->m_hfi.is_samp_n = !motor->m_hfi.is_samp_n;

		// ---------------------------------------------------------------------
		// 15e. 将 HFI 调制量写回 state_m，或预存给 V7 时刻更新（非 V0_V7 模式）
		// ---------------------------------------------------------------------
		if (conf_now->foc_control_sample_mode == FOC_CONTROL_SAMPLE_MODE_V0_V7)
		{
			// V0_V7 采样模式：直接将含 HFI 的调制量用于本周期 SVM
			state_m->mod_alpha_raw = mod_alpha_v7;
			state_m->mod_beta_raw = mod_beta_v7;
		}
		else
		{
#ifdef HW_HAS_PHASE_SHUNTS
			if (hfi_to_use == FOC_SENSOR_MODE_HFI_V2 || hfi_to_use == FOC_SENSOR_MODE_HFI_V4)
			{
				// V2/V4 相位分流模式：当前周期使用 V0 时刻的调制量（含负脉冲）
				utils_saturate_vector_2d(&mod_alpha_v0, &mod_beta_v0, SQRT3_BY_2 * 0.95);
				state_m->mod_alpha_raw = mod_alpha_v0;
				state_m->mod_beta_raw = mod_beta_v0;
			}
#endif

			// Delay adding the HFI voltage when not sampling in both 0 vectors, as it will cancel
			// itself with the opposite pulse from the previous HFI sample. This makes more sense
			// when drawing the SVM waveform.
			// 非 V0_V7 模式：将 V7 时刻含 HFI 的调制量预存，供下一次 timer update 在 V7 时刻写入
			foc_svm(mod_alpha_v7, mod_beta_v7,
					conf_now->l_max_duty, TMR1->pr,
					(uint32_t *)&motor->m_duty1_next,
					(uint32_t *)&motor->m_duty2_next,
					(uint32_t *)&motor->m_duty3_next,
					(uint32_t *)&state_m->svm_sector); // svm_sector already getting written here. Seems incorrect since it will only be used in the next update, but svm_sector seems unused so no issue.
			motor->m_duty_next_set = true;			   // 标记 V7 占空比已预置
		}
	}
	else
	{
		// ---------------------------------------------------------------------
		// 15f. 非 HFI 模式：重新打开电流滤波器并重置 HFI 状态
		// ---------------------------------------------------------------------
#ifdef HW_HAS_DUAL_MOTORS
		if (motor == &m_motor_2)
		{
			CURRENT_FILTER_ON_M2(); // 双电机：恢复电机 2 的电流滤波器
		}
		else
		{
			CURRENT_FILTER_ON(); // 双电机：恢复电机 1 的电流滤波器
		}
#else
		CURRENT_FILTER_ON(); // 单电机：恢复电流滤波器
#endif
		// 重置所有 HFI 内部状态，确保下次重新进入 HFI 时从干净状态开始
		motor->m_hfi.ind = 0;				  // 注入方向索引清零
		motor->m_hfi.ready = false;			  // 数据就绪标志清除
		motor->m_hfi.is_samp_n = false;		  // 从注入半周期开始
		motor->m_hfi.prev_sample = 0.0;		  // 基准样本清零
		motor->m_hfi.prev_sample_d = 0.0;	  // d 轴基准样本清零
		motor->m_hfi.double_integrator = 0.0; // 双积分器清零
	}

	// =========================================================================
	// 步骤 16：空间矢量脉宽调制（SVM）输出与 PWM 定时器写入
	// =========================================================================

	// 16a. 从定时器 TIM1 读取计数器顶值（ARR），用于计算 CCR 比较值
	// Set output (HW Dependent)
	uint32_t duty1, duty2, duty3, top;
	top = TMR1->pr;

	// 16b. 调用 foc_svm 将 αβ 调制量转换为三相 SVM 占空比（整数 CCR 值）
	//      SVM 将电压矢量映射到 6 个非零矢量扇区，并注入零模分量（SVPWM）
	//      以最大化直流母线电压利用率（比正弦 SPWM 高 15%）
	//      duty1/2/3 是三相的定时器比较寄存器值（0 ~ ARR/2）
	// Calculate the duty cycles for all the phases. This also injects a zero modulation signal to
	// be able to fully utilize the bus voltage. See https://microchipdeveloper.com/mct5001:start
	foc_svm(state_m->mod_alpha_raw, state_m->mod_beta_raw, conf_now->l_max_duty, top,
			&duty1, &duty2, &duty3, (uint32_t *)&state_m->svm_sector);

	// 16c. 将三相占空比写入对应的定时器比较寄存器
	if (motor == &m_motor_1)
	{
		// 变载波频率需要实时更新定时器 TOP(ARR)，否则实际 PWM 频率不会变化。
#ifndef HW_HAS_DUAL_MOTORS
		{
			float desired_freq = m_var_f_sw_freq;
#if VAR_FSW
			if (!m_is_measurement && m_fsw_target > 0.0f)
			{
				desired_freq = m_fsw_target;
			}
#endif
			TIMER_UPDATE_SAMP_TOP_M1(MCPWM_FOC_CURRENT_SAMP_OFFSET, (SYSTEM_CORE_CLOCK / (int)desired_freq));
			// Record the frequency that was actually applied to the timer.
			m_var_f_sw_freq = desired_freq;
		}
#endif
		// 电机 1 使用 TIM1（主定时器）
		TIMER_UPDATE_DUTY_M1(duty1, duty2, duty3);
#ifdef HW_HAS_DUAL_PARALLEL
		// 双并联模式下，同步更新 TIM8 的 ARR，保持两桥臂一致。
#ifndef HW_HAS_DUAL_MOTORS
		{
			float desired_freq_m2 = m_var_f_sw_freq;
			TIMER_UPDATE_SAMP_TOP_M2(MCPWM_FOC_CURRENT_SAMP_OFFSET, (SYSTEM_CORE_CLOCK / (int)desired_freq_m2));
		}
#endif
		// 双并联模式：电机 2 的 TIM8 同步写入相同占空比（两电机机械并联）
		TIMER_UPDATE_DUTY_M2(duty1, duty2, duty3);
#endif
	}
	else
	{
#ifndef HW_HAS_DUAL_PARALLEL
		// 双电机非并联模式：电机 2 使用 TIM8（独立定时器）
		TIMER_UPDATE_DUTY_M2(duty1, duty2, duty3);
#endif
	}

	// =========================================================================
	// 步骤 17：零占空比时切换为全下桥短路制动（降低损耗，提高低速制动力矩）
	// =========================================================================
	if (virtual_motor_is_connected() == false) // 虚拟电机仿真模式不操作硬件
	{
		// If all duty cycles are equal the phases should be shorted. Instead of
		// modulating the short we keep all low-side FETs on - that will draw less
		// power and not suffer from dead-time distortion. It also gives more
		// braking torque at low speed.
		if (conf_now->foc_short_ls_on_zero_duty && !do_hfi && duty1 == duty2 && duty2 == duty3)
		{
			// 三相占空比完全相等（等效为零矢量）且已配置零占空比短路：
			// 使用全下桥短路（Full Brake）代替 PWM 调制，
			// 优点：① 无开关损耗  ② 无死区失真  ③ 低速制动力矩更强
			if (motor->m_pwm_mode != FOC_PWM_FULL_BRAKE)
			{
				full_brake_hw(motor); // 切换为全下桥短路模式（仅在状态变化时调用）
			}
		}
		else
		{
			// 正常 PWM 驱动模式（或 HFI 模式下不允许短路制动）
			if (motor->m_pwm_mode != FOC_PWM_ENABLED)
			{
				start_pwm_hw(motor); // 切换回正常 PWM 输出模式（仅在状态变化时调用）
			}
		}
	}
}

static void update_valpha_vbeta(motor_all_state_t *motor, float mod_alpha, float mod_beta)
{
	motor_state_t *state_m = &motor->m_motor_state;
	mc_configuration *conf_now = motor->m_conf;
	float Va, Vb, Vc;

	volatile float *ofs_volt = conf_now->foc_offsets_voltage_undriven;
	if (motor->m_state == MC_STATE_RUNNING)
	{
		ofs_volt = conf_now->foc_offsets_voltage;
	}

#ifdef HW_HAS_DUAL_MOTORS
#ifdef HW_HAS_3_SHUNTS
	if (&m_motor_1 != motor)
	{
		Va = (ADC_V_L4_VOLTS - ofs_volt[0]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
		Vb = (ADC_V_L5_VOLTS - ofs_volt[1]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
		Vc = (ADC_V_L6_VOLTS - ofs_volt[2]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	}
	else
	{
		Va = (ADC_V_L1_VOLTS - ofs_volt[0]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
		Vb = (ADC_V_L2_VOLTS - ofs_volt[1]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
		Vc = (ADC_V_L3_VOLTS - ofs_volt[2]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	}
#else
	if (&m_motor_1 != motor)
	{
		Va = (ADC_V_L4_VOLTS - ofs_volt[0]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
		Vb = (ADC_V_L6_VOLTS - ofs_volt[2]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
		Vc = (ADC_V_L5_VOLTS - ofs_volt[1]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	}
	else
	{
		Va = (ADC_V_L1_VOLTS - ofs_volt[0]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
		Vb = (ADC_V_L3_VOLTS - ofs_volt[2]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
		Vc = (ADC_V_L2_VOLTS - ofs_volt[1]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	}
#endif
#else
#ifdef HW_HAS_3_SHUNTS
	Va = (ADC_V_L1_VOLTS - ofs_volt[0]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	Vb = (ADC_V_L2_VOLTS - ofs_volt[1]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	Vc = (ADC_V_L3_VOLTS - ofs_volt[2]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
#else
	Va = (ADC_V_L1_VOLTS - ofs_volt[0]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	Vb = (ADC_V_L3_VOLTS - ofs_volt[2]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	Vc = (ADC_V_L2_VOLTS - ofs_volt[1]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	// Va = (ADC_V_L2_VOLTS - ofs_volt[1]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	// Vb = (ADC_V_L3_VOLTS - ofs_volt[2]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;
	// Vc = (ADC_V_L1_VOLTS - ofs_volt[0]) * ((VIN_R1 + VIN_R2) / VIN_R2) * ADC_VOLTS_PH_FACTOR;

#endif
#endif

	// Deadtime compensation
	float s = state_m->phase_sin;
	float c = state_m->phase_cos;
	const float i_alpha_filter = c * state_m->id_filter - s * state_m->iq_filter;
	const float i_beta_filter = c * state_m->iq_filter + s * state_m->id_filter;
	const float ia_filter = i_alpha_filter;
	const float ib_filter = -0.5 * i_alpha_filter + SQRT3_BY_2 * i_beta_filter;
	const float ic_filter = -0.5 * i_alpha_filter - SQRT3_BY_2 * i_beta_filter;

	// mod_alpha_sign = 2/3*sign(ia) - 1/3*sign(ib) - 1/3*sign(ic)
	// mod_beta_sign  = 1/sqrt(3)*sign(ib) - 1/sqrt(3)*sign(ic)
	const float mod_alpha_filter_sgn = (1.0 / 3.0) * (2.0 * SIGN(ia_filter) - SIGN(ib_filter) - SIGN(ic_filter));
	const float mod_beta_filter_sgn = ONE_BY_SQRT3 * (SIGN(ib_filter) - SIGN(ic_filter));

	const float mod_comp_fact = conf_now->foc_dt_us * 1e-6 * m_var_f_sw_freq;
	const float mod_alpha_comp = mod_alpha_filter_sgn * mod_comp_fact;
	const float mod_beta_comp = mod_beta_filter_sgn * mod_comp_fact;

	mod_alpha -= mod_alpha_comp;
	mod_beta -= mod_beta_comp;

	state_m->va = Va;
	state_m->vb = Vb;
	state_m->vc = Vc;
	state_m->mod_alpha_measured = mod_alpha;
	state_m->mod_beta_measured = mod_beta;

	// v_alpha = 2/3*Va - 1/3*Vb - 1/3*Vc
	// v_beta  = 1/sqrt(3)*Vb - 1/sqrt(3)*Vc
	float v_alpha = (1.0 / 3.0) * (2.0 * Va - Vb - Vc);
	float v_beta = ONE_BY_SQRT3 * (Vb - Vc);

	// Keep the modulation updated so that the filter stays updated
	// even when the motor is undriven.
	if (motor->m_state != MC_STATE_RUNNING)
	{
		/* voltage_normalize = 1/(2/3*V_bus) */
		const float voltage_normalize = 1.5 / state_m->v_bus;

		mod_alpha = v_alpha * voltage_normalize;
		mod_beta = v_beta * voltage_normalize;
	}

	float abs_rpm = fabsf(RADPS2RPM_f(motor->m_speed_est_fast));

	float filter_const = 1.0;
	if (abs_rpm < 10000.0)
	{
		filter_const = utils_map(abs_rpm, 0.0, 10000.0, 0.01, 1.0);
	}

	float v_mag = NORM2_f(v_alpha, v_beta);
	// The 0.1 * v_mag term below compensates for the filter attenuation as the speed increases.
	// It is chosen by trial and error, so this can be improved.
	UTILS_LP_FAST(state_m->v_mag_filter, v_mag + 0.1 * v_mag * filter_const, filter_const);
	UTILS_LP_FAST(state_m->mod_alpha_filter, mod_alpha, filter_const);
	UTILS_LP_FAST(state_m->mod_beta_filter, mod_beta, filter_const);
	UTILS_NAN_ZERO(state_m->v_mag_filter);
	UTILS_NAN_ZERO(state_m->mod_alpha_filter);
	UTILS_NAN_ZERO(state_m->mod_beta_filter);

	mod_alpha = state_m->mod_alpha_filter;
	mod_beta = state_m->mod_beta_filter;

	if (motor->m_state == MC_STATE_RUNNING)
	{
#ifdef HW_HAS_PHASE_FILTERS
		if (conf_now->foc_phase_filter_enable && abs_rpm < conf_now->foc_phase_filter_max_erpm)
		{
			float mod_mag = NORM2_f(mod_alpha, mod_beta);
			float v_mag_mod = mod_mag * (2.0 / 3.0) * state_m->v_bus;

			if (!conf_now->foc_phase_filter_disable_fault && fabsf(v_mag_mod - state_m->v_mag_filter) > (conf_now->l_max_vin * 0.05))
			{
				mc_interface_set_fault_info("v_mag_mod: %.2f, v_mag_filter: %.2f", 2, v_mag_mod, state_m->v_mag_filter);
				mc_interface_fault_stop(FAULT_CODE_PHASE_FILTER, &m_motor_1 != motor, true);
			}

			// Compensate for the phase delay by using the direction of the modulation
			// together with the magnitude from the phase filters
			if (mod_mag > 0.04)
			{
				state_m->v_alpha = mod_alpha / mod_mag * state_m->v_mag_filter;
				state_m->v_beta = mod_beta / mod_mag * state_m->v_mag_filter;
			}
			else
			{
				state_m->v_alpha = v_alpha;
				state_m->v_beta = v_beta;
			}

			state_m->is_using_phase_filters = true;
		}
		else
		{
#endif
			state_m->v_alpha = mod_alpha * (2.0 / 3.0) * state_m->v_bus;
			state_m->v_beta = mod_beta * (2.0 / 3.0) * state_m->v_bus;
			state_m->is_using_phase_filters = false;
#ifdef HW_HAS_PHASE_FILTERS
		}
#endif
	}
	else
	{
		state_m->v_alpha = v_alpha;
		state_m->v_beta = v_beta;
		state_m->is_using_phase_filters = false;

#ifdef HW_USE_LINE_TO_LINE
		// rotate alpha-beta 30 degrees to compensate for line-to-line phase voltage sensing
		float x_tmp = state_m->v_alpha;
		float y_tmp = state_m->v_beta;

		state_m->v_alpha = x_tmp * COS_MINUS_30_DEG - y_tmp * SIN_MINUS_30_DEG;
		state_m->v_beta = x_tmp * SIN_MINUS_30_DEG + y_tmp * COS_MINUS_30_DEG;

		// compensate voltage amplitude
		state_m->v_alpha *= ONE_BY_SQRT3;
		state_m->v_beta *= ONE_BY_SQRT3;
#endif
	}
}

static void stop_pwm_hw(motor_all_state_t *motor)
{
	motor->m_id_set = 0.0;
	motor->m_iq_set = 0.0;
	tmr_type *pwm_timer = TMR1;
#ifdef HW_HAS_DUAL_MOTORS
	if (motor != &m_motor_1)
	{
		pwm_timer = TMR8;
	}
#endif

	tmr_output_channel_mode_select(pwm_timer, TMR_SELECT_CHANNEL_1,
								   TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(pwm_timer, TMR_SELECT_CHANNEL_2,
								   TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(pwm_timer, TMR_SELECT_CHANNEL_3,
								   TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_1C, FALSE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_2C, FALSE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_3C, FALSE);
	tmr_event_sw_trigger(pwm_timer, TMR_HALL_SWTRIG);

#ifdef HW_HAS_DUAL_PARALLEL
	tmr_output_channel_mode_select(TMR8, TMR_SELECT_CHANNEL_1, TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(TMR8, TMR_SELECT_CHANNEL_2, TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(TMR8, TMR_SELECT_CHANNEL_3, TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_1C, FALSE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_2C, FALSE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_3C, FALSE);
	tmr_event_sw_trigger(TMR8, TMR_HALL_SWTRIG);
#endif

	if (motor == &m_motor_1)
	{
#ifdef HW_HAS_DRV8313
		DISABLE_BR();
#endif
		PHASE_FILTER_OFF();
#ifdef HW_HAS_DUAL_PARALLEL
#ifdef HW_HAS_DRV8313_2
		DISABLE_BR_2();
#endif
		PHASE_FILTER_OFF_M2();
#endif
	}
#ifdef HW_HAS_DUAL_MOTORS
	else
	{
#ifdef HW_HAS_DRV8313_2
		DISABLE_BR_2();
#endif
		PHASE_FILTER_OFF_M2();
	}
#endif
	motor->m_pwm_mode = FOC_PWM_DISABLED;
}

static void start_pwm_hw(motor_all_state_t *motor)
{
	tmr_type *pwm_timer = TMR1;
#ifdef HW_HAS_DUAL_MOTORS
	if (motor != &m_motor_1)
	{
		pwm_timer = TMR8;
	}
#endif
	tmr_output_channel_mode_select(pwm_timer, TMR_SELECT_CHANNEL_1,
								   TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_output_channel_mode_select(pwm_timer, TMR_SELECT_CHANNEL_2,
								   TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_output_channel_mode_select(pwm_timer, TMR_SELECT_CHANNEL_3,
								   TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_1C, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_2C, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_3C, TRUE);
	tmr_event_sw_trigger(pwm_timer, TMR_HALL_SWTRIG);

#ifdef HW_HAS_DUAL_PARALLEL
	tmr_output_channel_mode_select(TMR8, TMR_SELECT_CHANNEL_1, TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_output_channel_mode_select(TMR8, TMR_SELECT_CHANNEL_2, TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_output_channel_mode_select(TMR8, TMR_SELECT_CHANNEL_3, TMR_OUTPUT_CONTROL_PWM_MODE_A);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_1C, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_2C, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_3C, TRUE);
	tmr_event_sw_trigger(TMR8, TMR_HALL_SWTRIG);
#endif

	if (motor == &m_motor_1)
	{
#ifdef HW_HAS_DRV8313
		ENABLE_BR();
#endif
		PHASE_FILTER_ON();
#ifdef HW_HAS_DUAL_PARALLEL
#ifdef HW_HAS_DRV8313_2
		ENABLE_BR_2();
#endif
		PHASE_FILTER_ON_M2();
#endif
	}
#ifdef HW_HAS_DUAL_MOTORS
	else
	{
#ifdef HW_HAS_DRV8313_2
		ENABLE_BR_2();
#endif
		PHASE_FILTER_ON_M2();
	}
#endif
	motor->m_pwm_mode = FOC_PWM_ENABLED;
}

static void full_brake_hw(motor_all_state_t *motor)
{
	tmr_type *pwm_timer = TMR1;
#ifdef HW_HAS_DUAL_MOTORS
	if (motor != &m_motor_1)
	{
		pwm_timer = TMR8;
	}
#endif
	tmr_output_channel_mode_select(pwm_timer, TMR_SELECT_CHANNEL_1,
								   TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(pwm_timer, TMR_SELECT_CHANNEL_2,
								   TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(pwm_timer, TMR_SELECT_CHANNEL_3,
								   TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_1C, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_2C, TRUE);
	tmr_channel_enable(pwm_timer, TMR_SELECT_CHANNEL_3C, TRUE);
	tmr_event_sw_trigger(pwm_timer, TMR_HALL_SWTRIG);

#ifdef HW_HAS_DUAL_PARALLEL
	tmr_output_channel_mode_select(TMR8, TMR_SELECT_CHANNEL_1, TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(TMR8, TMR_SELECT_CHANNEL_2, TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(TMR8, TMR_SELECT_CHANNEL_3, TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_1C, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_2C, TRUE);
	tmr_channel_enable(TMR8, TMR_SELECT_CHANNEL_3C, TRUE);
	tmr_event_sw_trigger(TMR8, TMR_HALL_SWTRIG);
#endif

	if (motor == &m_motor_1)
	{
#ifdef HW_HAS_DRV8313
		ENABLE_BR();
#endif
		PHASE_FILTER_ON();
#ifdef HW_HAS_DUAL_PARALLEL
#ifdef HW_HAS_DRV8313_2
		ENABLE_BR_2();
#endif
		PHASE_FILTER_ON_M2();
#endif
	}
#ifdef HW_HAS_DUAL_MOTORS
	else
	{
#ifdef HW_HAS_DRV8313_2
		ENABLE_BR_2();
#endif
		PHASE_FILTER_ON_M2();
	}
#endif
	motor->m_pwm_mode = FOC_PWM_FULL_BRAKE;
}

static void terminal_plot_hfi(int argc, const char **argv)
{
	if (argc == 2)
	{
		int d = -1;
		sscanf(argv[1], "%d", &d);

		if (d == 0 || d == 1 || d == 2 || d == 3)
		{
			get_motor_now()->m_hfi_plot_en = d;
			if (get_motor_now()->m_hfi_plot_en == 1)
			{
				get_motor_now()->m_hfi_plot_sample = 0.0;
				commands_init_plot("Sample", "Value");
				commands_plot_add_graph("Phase");
				commands_plot_add_graph("Phase bin1");
				commands_plot_add_graph("Ld - Lq (uH");
				commands_plot_add_graph("L Diff Sat (uH)");
				commands_plot_add_graph("L Avg (uH)");
			}
			else if (get_motor_now()->m_hfi_plot_en == 2)
			{
				get_motor_now()->m_hfi_plot_sample = 0.0;
				commands_init_plot("Sample Index", "Value");
				commands_plot_add_graph("Current (A)");
				commands_plot_add_graph("Inductance (uH)");
			}
			else if (get_motor_now()->m_hfi_plot_en == 3)
			{
				get_motor_now()->m_hfi_plot_sample = 0.0;
				commands_init_plot("Sample Index", "Value");
				commands_plot_add_graph("Inductance");
				;
			}

			commands_printf(get_motor_now()->m_hfi_plot_en ? "HFI plot enabled" : "HFI plot disabled");
		}
		else
		{
			commands_printf("Invalid Argument. en has to be 0, 1, 2 or 3.\n");
		}
	}
	else
	{
		commands_printf("This command requires one argument.\n");
	}
}
