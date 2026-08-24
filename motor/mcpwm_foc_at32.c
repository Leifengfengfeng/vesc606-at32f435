/*
	Copyright 2016 - 2021 Benjamin Vedder benjamin@vedder.se

	AT32F435 native TMR1 and ADC/DMA foundation for the VESC FOC path. The
	setup follows the original mcpwm_foc timer and sampling sequence, using
	the AT32F435/437 V2.2.6 peripheral model throughout. No STM32 timer, ADC
	or DMA type or register alias is used here.
*/

#include "ch.h"
#include "hal.h"

#include "hw_72_240DHP.h"
#include "mcpwm_foc_at32.h"

#include "at32f435_437_adc.h"
#include "at32f435_437_crm.h"
#include "at32f435_437_dma.h"
#include "at32f435_437_tmr.h"

#define PWM_PIN_MODE (PAL_AT32_MODE_MUX | PAL_AT32_OTYPE_PUSHPULL | \
	PAL_AT32_DRIVE_STRONGER | PAL_AT32_PULL_NONE | PAL_AT32_MUX(1U))

#define PWM_STATUS_CLOCK       (1U << 0U)
#define PWM_STATUS_BASE        (1U << 1U)
#define PWM_STATUS_CENTER      (1U << 2U)
#define PWM_STATUS_CHANNELS    (1U << 3U)
#define PWM_STATUS_COMPARE     (1U << 4U)
#define PWM_STATUS_DEADTIME    (1U << 5U)
#define PWM_STATUS_RUNNING     (1U << 6U)
#define PWM_STATUS_GPIO        (1U << 7U)

#define ADC_STATUS_CLOCKS      (1U << 0U)
#define ADC_STATUS_COMMON      (1U << 1U)
#define ADC_STATUS_ORDINARY    (1U << 2U)
#define ADC_STATUS_PREEMPT     (1U << 3U)
#define ADC_STATUS_TRIGGER     (1U << 4U)
#define ADC_STATUS_DMA         (1U << 5U)
#define ADC_STATUS_TIMER_SYNC  (1U << 6U)
#define ADC_STATUS_LIVE_DATA   (1U << 7U)

#define ADC_CALIBRATION_TIMEOUT_LOOPS  2880000U
#define ADC_DMA_IRQ_PRIORITY           5U
#define ADC_ERROR_IRQ_PRIORITY         6U
#define ADC_TMR2_PERIOD                 0xFFFFU
#define ADC_TMR2_COMPARE                1U

#if (HW_ADC_CHANNELS != 12) || (HW_ADC_NBR_CONV != 4) || \
	(ADC_IND_SENS1 != 0) || (ADC_IND_SENS2 != 1) || \
	(ADC_IND_SENS3 != 2) || (ADC_IND_CURR1 != 3) || \
	(ADC_IND_CURR2 != 4) || (ADC_IND_CURR3 != 5) || \
	(ADC_IND_EXT != 6) || (ADC_IND_EXT2 != 7) || \
	(ADC_IND_TEMP_MOS != 8) || (ADC_IND_VREFINT != 9) || \
	(ADC_IND_TEMP_MOTOR != 10) || (ADC_IND_VIN_SENS != 11)
#error "72_240DHP ADC indexes no longer match AT32 common DMA mode 1 packing"
#endif

volatile uint16_t ADC_Value[HW_ADC_CHANNELS] __attribute__((aligned(4)));
volatile uint32_t at32_adc_dma_full_count;
volatile uint32_t at32_adc_dma_error_count;
volatile uint32_t at32_adc1_overflow_count;
volatile uint32_t at32_adc2_overflow_count;
volatile uint32_t at32_adc3_overflow_count;
volatile uint32_t at32_adc_fault_latched;

static void adc_fault_stop_sampling(void) {
	at32_adc_fault_latched = 1U;
	tmr_counter_enable(TMR2, FALSE);
	dma_channel_enable(DMA1_CHANNEL1, FALSE);
}

static bool adc_wait_ready(adc_type *adc) {
	uint32_t timeout = ADC_CALIBRATION_TIMEOUT_LOOPS;

	while ((adc_flag_get(adc, ADC_RDY_FLAG) == RESET) && (timeout > 0U)) {
		timeout--;
	}
	return timeout > 0U;
}

static bool adc_calibrate(adc_type *adc) {
	uint32_t timeout = ADC_CALIBRATION_TIMEOUT_LOOPS;

	adc_calibration_init(adc);
	while (adc_calibration_init_status_get(adc) && (timeout > 0U)) {
		timeout--;
	}
	if (timeout == 0U) {
		return false;
	}

	timeout = ADC_CALIBRATION_TIMEOUT_LOOPS;
	adc_calibration_start(adc);
	while (adc_calibration_status_get(adc) && (timeout > 0U)) {
		timeout--;
	}
	return timeout > 0U;
}

static void adc_sampling_timer_init(void) {
	tmr_output_config_type output;

	crm_periph_clock_enable(CRM_TMR2_PERIPH_CLOCK, TRUE);
	tmr_reset(TMR2);
	tmr_base_init(TMR2, ADC_TMR2_PERIOD, 0U);
	tmr_cnt_dir_set(TMR2, TMR_COUNT_UP);
	tmr_counter_value_set(TMR2, 0U);

	tmr_output_default_para_init(&output);
	output.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
	output.oc_output_state = TRUE;
	output.occ_output_state = FALSE;
	output.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
	output.oc_idle_state = FALSE;
	tmr_output_channel_config(TMR2, TMR_SELECT_CHANNEL_2, &output);
	tmr_channel_value_set(TMR2, TMR_SELECT_CHANNEL_2, ADC_TMR2_COMPARE);
	tmr_output_channel_buffer_enable(TMR2, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_buffer_enable(TMR2, TRUE);
	tmr_period_buffer_enable(TMR2, TRUE);
	tmr_channel_enable(TMR2, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_event_sw_trigger(TMR2, TMR_OVERFLOW_SWTRIG);

	/* Original VESC chain: TMR1 update -> TMR2 reset -> TMR2 CH2 edge. */
	tmr_primary_mode_select(TMR1, TMR_PRIMARY_SEL_OVERFLOW);
	tmr_sub_sync_mode_set(TMR1, TRUE);
	tmr_trigger_input_select(TMR2, TMR_SUB_INPUT_SEL_IS0);
	tmr_sub_mode_select(TMR2, TMR_SUB_RESET_MODE);
}

static void adc_dma_init(void) {
	dma_init_type dma;

	crm_periph_clock_enable(CRM_DMA1_PERIPH_CLOCK, TRUE);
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
}

static void adc_peripherals_init(void) {
	adc_common_config_type common;
	adc_base_config_type base;

	crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_ADC2_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_ADC3_PERIPH_CLOCK, TRUE);
	adc_reset();

	adc_common_default_para_init(&common);
	common.combine_mode = ADC_ORDINARY_SMLT_ONLY_TWOSLAVE_MODE;
	common.div = ADC_HCLK_DIV_4;
	common.common_dma_mode = ADC_COMMON_DMAMODE_1;
	common.common_dma_request_repeat_state = TRUE;
	common.sampling_interval = ADC_SAMPLING_INTERVAL_5CYCLES;
	common.tempervintrv_state = TRUE;
	common.vbat_state = FALSE;
	adc_common_config(&common);

	adc_base_default_para_init(&base);
	base.sequence_mode = TRUE;
	base.repeat_mode = FALSE;
	base.data_align = ADC_RIGHT_ALIGNMENT;
	base.ordinary_channel_length = HW_ADC_NBR_CONV;
	adc_base_config(ADC1, &base);
	adc_base_config(ADC2, &base);
	adc_base_config(ADC3, &base);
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
}

static bool pin_is_mux_1(ioportid_t port, uint32_t pin) {
	uint32_t mode = (port->cfgr >> (pin * 2U)) & 3U;
	uint32_t mux;

	if (pin < 8U) {
		mux = (port->muxl >> (pin * 4U)) & 15U;
	} else {
		mux = (port->muxh >> ((pin - 8U) * 4U)) & 15U;
	}

	return (mode == GPIO_MODE_MUX) && (mux == GPIO_MUX_1);
}

void mcpwm_foc_at32_init(void) {
	tmr_output_config_type output;
	tmr_brkdt_config_type brkdt;
	const uint32_t compare = MCPWM_FOC_AT32_PERIOD / 2U;

	/* Keep the pins disconnected from TMR1 until its output is configured. */
	crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, TRUE);
	tmr_reset(TMR1);
	tmr_base_init(TMR1, MCPWM_FOC_AT32_PERIOD, 0U);
	tmr_cnt_dir_set(TMR1, TMR_COUNT_TWO_WAY_1);
	tmr_repetition_counter_set(TMR1, 0U);

	tmr_output_default_para_init(&output);
	output.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
	output.oc_output_state = TRUE;
	output.occ_output_state = TRUE;
	output.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
	output.occ_polarity = TMR_OUTPUT_ACTIVE_HIGH;
	/* Preserve the original VESC TIM1 idle-state selection. */
	output.oc_idle_state = TRUE;
	output.occ_idle_state = TRUE;

	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_1, &output);
	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_2, &output);
	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_3, &output);
	tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_1, compare);
	tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_2, compare);
	tmr_channel_value_set(TMR1, TMR_SELECT_CHANNEL_3, compare);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_buffer_enable(TMR1, TRUE);
	tmr_period_buffer_enable(TMR1, TRUE);

	/*
	 * 480 ns at 288 MHz uses the nonlinear DTC range:
	 * (64 + 5) * 2 / 288 MHz = 479.17 ns, encoded as 0x85.
	 */
	tmr_brkdt_default_para_init(&brkdt);
	brkdt.deadtime = MCPWM_FOC_AT32_DEADTIME_REG;
	brkdt.brk_enable = FALSE;
	brkdt.brk_polarity = TMR_BRK_INPUT_ACTIVE_HIGH;
	brkdt.auto_output_enable = FALSE;
	brkdt.fcsoen_state = TRUE;
	brkdt.fcsodis_state = TRUE;
	brkdt.wp_level = TMR_WP_OFF;
	tmr_brkdt_config(TMR1, &brkdt);

	/* Load all preloaded values while the main output is still disabled. */
	tmr_event_sw_trigger(TMR1, TMR_OVERFLOW_SWTRIG);

	/* Start valid complementary waveforms before connecting TMR1 to the pins. */
	tmr_output_enable(TMR1, TRUE);
	tmr_counter_enable(TMR1, TRUE);
	palSetPadMode(GPIOA, 8U, PWM_PIN_MODE);
	palSetPadMode(GPIOA, 9U, PWM_PIN_MODE);
	palSetPadMode(GPIOA, 10U, PWM_PIN_MODE);
	palSetPadMode(GPIOB, 13U, PWM_PIN_MODE);
	palSetPadMode(GPIOB, 14U, PWM_PIN_MODE);
	palSetPadMode(GPIOB, 15U, PWM_PIN_MODE);
}

bool mcpwm_foc_at32_adc_init(void) {
	for (uint32_t i = 0U; i < HW_ADC_CHANNELS; i++) {
		ADC_Value[i] = 0U;
	}
	at32_adc_dma_full_count = 0U;
	at32_adc_dma_error_count = 0U;
	at32_adc1_overflow_count = 0U;
	at32_adc2_overflow_count = 0U;
	at32_adc3_overflow_count = 0U;
	at32_adc_fault_latched = 0U;

	adc_sampling_timer_init();
	adc_dma_init();
	adc_peripherals_init();

	adc_enable(ADC1, TRUE);
	adc_enable(ADC2, TRUE);
	adc_enable(ADC3, TRUE);
	if (!adc_wait_ready(ADC1) || !adc_wait_ready(ADC2) ||
		!adc_wait_ready(ADC3)) {
		mcpwm_foc_at32_adc_stop();
		return false;
	}
	if (!adc_calibrate(ADC1) || !adc_calibrate(ADC2) ||
		!adc_calibrate(ADC3)) {
		mcpwm_foc_at32_adc_stop();
		return false;
	}

	adc_flag_clear(ADC1, ADC_OCCO_FLAG);
	adc_flag_clear(ADC2, ADC_OCCO_FLAG);
	adc_flag_clear(ADC3, ADC_OCCO_FLAG);
	dma_flag_clear(DMA1_GL1_FLAG);
	nvicEnableVector((uint32_t)DMA1_Channel1_IRQn, ADC_DMA_IRQ_PRIORITY);
	nvicEnableVector((uint32_t)ADC1_2_3_IRQn, ADC_ERROR_IRQ_PRIORITY);
	dma_channel_enable(DMA1_CHANNEL1, TRUE);
	tmr_counter_enable(TMR2, TRUE);

	return true;
}

void mcpwm_foc_at32_adc_stop(void) {
	nvicDisableVector((uint32_t)DMA1_Channel1_IRQn);
	nvicDisableVector((uint32_t)ADC1_2_3_IRQn);

	if (CRM->apb1en_bit.tmr2en != 0U) {
		tmr_counter_enable(TMR2, FALSE);
	}
	if (CRM->ahben1_bit.dma1en != 0U) {
		dma_channel_enable(DMA1_CHANNEL1, FALSE);
	}
	if ((CRM->apb2en_bit.adc1en != 0U) &&
		(CRM->apb2en_bit.adc2en != 0U) &&
		(CRM->apb2en_bit.adc3en != 0U)) {
		adc_ordinary_conversion_trigger_set(ADC1,
			ADC_ORDINARY_TRIG_TMR2CH2, ADC_ORDINARY_TRIG_EDGE_NONE);
		adc_enable(ADC1, FALSE);
		adc_enable(ADC2, FALSE);
		adc_enable(ADC3, FALSE);
	}
}

void mcpwm_foc_at32_stop(void) {
	mcpwm_foc_at32_adc_stop();

	/* Match the original VESC stop state before disconnecting the pins. */
	tmr_output_channel_mode_select(TMR1, TMR_SELECT_CHANNEL_1,
		TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(TMR1, TMR_SELECT_CHANNEL_2,
		TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_output_channel_mode_select(TMR1, TMR_SELECT_CHANNEL_3,
		TMR_OUTPUT_CONTROL_FORCE_LOW);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_1C, FALSE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_2C, FALSE);
	tmr_channel_enable(TMR1, TMR_SELECT_CHANNEL_3C, FALSE);
	tmr_event_sw_trigger(TMR1, TMR_HALL_SWTRIG);

	/* GPIO input mode makes the following OEN transition electrically inert. */
	palSetPadMode(GPIOA, 8U, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 9U, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 10U, PAL_MODE_INPUT);
	palSetPadMode(GPIOB, 13U, PAL_MODE_INPUT);
	palSetPadMode(GPIOB, 14U, PAL_MODE_INPUT);
	palSetPadMode(GPIOB, 15U, PAL_MODE_INPUT);
	tmr_output_enable(TMR1, FALSE);
	tmr_counter_enable(TMR1, FALSE);
}

uint32_t mcpwm_foc_at32_status(void) {
	uint32_t status = 0U;
	const uint32_t compare = MCPWM_FOC_AT32_PERIOD / 2U;

	if (CRM->apb2en_bit.tmr1en != 0U) {
		status |= PWM_STATUS_CLOCK;
	}
	if ((TMR1->pr == MCPWM_FOC_AT32_PERIOD) && (TMR1->div == 0U)) {
		status |= PWM_STATUS_BASE;
	}
	if (TMR1->ctrl1_bit.cnt_dir == TMR_COUNT_TWO_WAY_1) {
		status |= PWM_STATUS_CENTER;
	}
	if ((TMR1->cctrl_bit.c1en != 0U) &&
		(TMR1->cctrl_bit.c1cen != 0U) &&
		(TMR1->cctrl_bit.c2en != 0U) &&
		(TMR1->cctrl_bit.c2cen != 0U) &&
		(TMR1->cctrl_bit.c3en != 0U) &&
		(TMR1->cctrl_bit.c3cen != 0U)) {
		status |= PWM_STATUS_CHANNELS;
	}
	if ((TMR1->c1dt == compare) && (TMR1->c2dt == compare) &&
		(TMR1->c3dt == compare)) {
		status |= PWM_STATUS_COMPARE;
	}
	if ((TMR1->brk_bit.dtc == MCPWM_FOC_AT32_DEADTIME_REG) &&
		(TMR1->brk_bit.brken == 0U) && (TMR1->brk_bit.aoen == 0U)) {
		status |= PWM_STATUS_DEADTIME;
	}
	if ((TMR1->ctrl1_bit.tmren != 0U) && (TMR1->brk_bit.oen != 0U)) {
		status |= PWM_STATUS_RUNNING;
	}
	if (pin_is_mux_1(GPIOA, 8U) && pin_is_mux_1(GPIOA, 9U) &&
		pin_is_mux_1(GPIOA, 10U) && pin_is_mux_1(GPIOB, 13U) &&
		pin_is_mux_1(GPIOB, 14U) && pin_is_mux_1(GPIOB, 15U)) {
		status |= PWM_STATUS_GPIO;
	}

	return status;
}

uint32_t mcpwm_foc_at32_adc_status(void) {
	uint32_t status = 0U;
	bool values_valid = true;

	if ((CRM->apb2en_bit.adc1en != 0U) &&
		(CRM->apb2en_bit.adc2en != 0U) &&
		(CRM->apb2en_bit.adc3en != 0U) &&
		(CRM->ahben1_bit.dma1en != 0U) &&
		(CRM->apb1en_bit.tmr2en != 0U)) {
		status |= ADC_STATUS_CLOCKS;
	}
	if ((ADCCOM->cctrl_bit.mssel ==
			ADC_ORDINARY_SMLT_ONLY_TWOSLAVE_MODE) &&
		(ADCCOM->cctrl_bit.adcdiv == ADC_HCLK_DIV_4) &&
		(ADCCOM->cctrl_bit.msdmasel_l == ADC_COMMON_DMAMODE_1) &&
		(ADCCOM->cctrl_bit.msdmasel_h == 0U) &&
		(ADCCOM->cctrl_bit.msdrcen != 0U) &&
		(ADCCOM->cctrl_bit.itsrven != 0U)) {
		status |= ADC_STATUS_COMMON;
	}
	if ((ADC1->osq1_bit.oclen == (HW_ADC_NBR_CONV - 1U)) &&
		(ADC2->osq1_bit.oclen == (HW_ADC_NBR_CONV - 1U)) &&
		(ADC3->osq1_bit.oclen == (HW_ADC_NBR_CONV - 1U)) &&
		(ADC1->osq3_bit.osn1 == ADC_CHANNEL_0) &&
		(ADC1->osq3_bit.osn2 == ADC_CHANNEL_10) &&
		(ADC1->osq3_bit.osn3 == ADC_CHANNEL_5) &&
		(ADC1->osq3_bit.osn4 == ADC_CHANNEL_17) &&
		(ADC2->osq3_bit.osn1 == ADC_CHANNEL_1) &&
		(ADC2->osq3_bit.osn2 == ADC_CHANNEL_11) &&
		(ADC2->osq3_bit.osn3 == ADC_CHANNEL_6) &&
		(ADC2->osq3_bit.osn4 == ADC_CHANNEL_14) &&
		(ADC3->osq3_bit.osn1 == ADC_CHANNEL_2) &&
		(ADC3->osq3_bit.osn2 == ADC_CHANNEL_12) &&
		(ADC3->osq3_bit.osn3 == ADC_CHANNEL_3) &&
		(ADC3->osq3_bit.osn4 == ADC_CHANNEL_13)) {
		status |= ADC_STATUS_ORDINARY;
	}
	if ((ADC1->psq_bit.pclen == (HW_ADC_INJ_CHANNELS - 1U)) &&
		(ADC2->psq_bit.pclen == (HW_ADC_INJ_CHANNELS - 1U)) &&
		(ADC3->psq_bit.pclen == (HW_ADC_INJ_CHANNELS - 1U)) &&
		(ADC1->psq_bit.psn2 == ADC_CHANNEL_10) &&
		(ADC1->psq_bit.psn3 == ADC_CHANNEL_10) &&
		(ADC1->psq_bit.psn4 == ADC_CHANNEL_10) &&
		(ADC2->psq_bit.psn2 == ADC_CHANNEL_11) &&
		(ADC2->psq_bit.psn3 == ADC_CHANNEL_11) &&
		(ADC2->psq_bit.psn4 == ADC_CHANNEL_11) &&
		(ADC3->psq_bit.psn2 == ADC_CHANNEL_12) &&
		(ADC3->psq_bit.psn3 == ADC_CHANNEL_12) &&
		(ADC3->psq_bit.psn4 == ADC_CHANNEL_12)) {
		status |= ADC_STATUS_PREEMPT;
	}
	if ((ADC1->ctrl2_bit.octesel_h == 0U) &&
		(ADC1->ctrl2_bit.octesel_l == ADC_ORDINARY_TRIG_TMR2CH2) &&
		(ADC1->ctrl2_bit.ocete == ADC_ORDINARY_TRIG_EDGE_FALLING) &&
		(ADC2->ctrl2_bit.ocete == ADC_ORDINARY_TRIG_EDGE_NONE) &&
		(ADC3->ctrl2_bit.ocete == ADC_ORDINARY_TRIG_EDGE_NONE)) {
		status |= ADC_STATUS_TRIGGER;
	}
	if ((DMA1_CHANNEL1->ctrl_bit.chen != 0U) &&
		(DMA1_CHANNEL1->ctrl_bit.lm != 0U) &&
		(DMA1_CHANNEL1->ctrl_bit.mincm != 0U) &&
		(DMA1_CHANNEL1->ctrl_bit.pincm == 0U) &&
		(DMA1_CHANNEL1->ctrl_bit.pwidth ==
			DMA_PERIPHERAL_DATA_WIDTH_HALFWORD) &&
		(DMA1_CHANNEL1->ctrl_bit.mwidth ==
			DMA_MEMORY_DATA_WIDTH_HALFWORD) &&
		(DMA1_CHANNEL1->paddr == (uint32_t)&ADCCOM->codt) &&
		(DMA1_CHANNEL1->maddr == (uint32_t)&ADC_Value[0]) &&
		(DMA1MUX_CHANNEL1->muxctrl_bit.reqsel == DMAMUX_DMAREQ_ID_ADC1)) {
		status |= ADC_STATUS_DMA;
	}
	if ((TMR1->ctrl2_bit.ptos == TMR_PRIMARY_SEL_OVERFLOW) &&
		(TMR1->stctrl_bit.sts != 0U) &&
		(TMR2->pr == ADC_TMR2_PERIOD) && (TMR2->div == 0U) &&
		(TMR2->c2dt == ADC_TMR2_COMPARE) &&
		(TMR2->cctrl_bit.c2en != 0U) &&
		(TMR2->stctrl_bit.stis == TMR_SUB_INPUT_SEL_IS0) &&
		(TMR2->stctrl_bit.smsel == TMR_SUB_RESET_MODE)) {
		status |= ADC_STATUS_TIMER_SYNC;
	}

	for (uint32_t i = 0U; i < HW_ADC_CHANNELS; i++) {
		if (ADC_Value[i] > 4095U) {
			values_valid = false;
		}
	}
	if ((ADC1->ctrl2_bit.adcen != 0U) &&
		(ADC2->ctrl2_bit.adcen != 0U) &&
		(ADC3->ctrl2_bit.adcen != 0U) &&
		(TMR2->ctrl1_bit.tmren != 0U) &&
		(NVIC_GetEnableIRQ(DMA1_Channel1_IRQn) != 0U) &&
		(NVIC_GetEnableIRQ(ADC1_2_3_IRQn) != 0U) &&
		(NVIC_GetEnableIRQ(TMR2_GLOBAL_IRQn) == 0U) &&
		(at32_adc_dma_full_count > 0U) && values_valid &&
		(ADC_Value[ADC_IND_VREFINT] > 0U) &&
		(at32_adc_dma_error_count == 0U) &&
		(at32_adc1_overflow_count == 0U) &&
		(at32_adc2_overflow_count == 0U) &&
		(at32_adc3_overflow_count == 0U) &&
		(at32_adc_fault_latched == 0U)) {
		status |= ADC_STATUS_LIVE_DATA;
	}

	return status;
}

OSAL_IRQ_HANDLER(Vector120) {
	OSAL_IRQ_PROLOGUE();
	if (dma_interrupt_flag_get(DMA1_FDT1_FLAG) != RESET) {
		dma_flag_clear(DMA1_FDT1_FLAG);
		at32_adc_dma_full_count++;
	}
	if (dma_interrupt_flag_get(DMA1_DTERR1_FLAG) != RESET) {
		dma_flag_clear(DMA1_DTERR1_FLAG);
		at32_adc_dma_error_count++;
		adc_fault_stop_sampling();
	}
	OSAL_IRQ_EPILOGUE();
}

OSAL_IRQ_HANDLER(Vector88) {
	bool overflow = false;

	OSAL_IRQ_PROLOGUE();
	if (adc_interrupt_flag_get(ADC1, ADC_OCCO_FLAG) != RESET) {
		adc_flag_clear(ADC1, ADC_OCCO_FLAG);
		at32_adc1_overflow_count++;
		overflow = true;
	}
	if (adc_interrupt_flag_get(ADC2, ADC_OCCO_FLAG) != RESET) {
		adc_flag_clear(ADC2, ADC_OCCO_FLAG);
		at32_adc2_overflow_count++;
		overflow = true;
	}
	if (adc_interrupt_flag_get(ADC3, ADC_OCCO_FLAG) != RESET) {
		adc_flag_clear(ADC3, ADC_OCCO_FLAG);
		at32_adc3_overflow_count++;
		overflow = true;
	}
	if (overflow) {
		adc_fault_stop_sampling();
	}
	OSAL_IRQ_EPILOGUE();
}
