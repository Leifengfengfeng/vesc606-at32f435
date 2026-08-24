/*
	Copyright 2018 Benjamin Vedder	benjamin@vedder.se

	This file is part of the VESC firmware.

	This program is free software: you can redistribute it and/or modify
	it under the terms of the GNU General Public License as published by
	the Free Software Foundation, either version 3 of the License, or
	(at your option) any later version.
*/

/*
 * AT32F435 safe GPIO stage for 72_240DHP.
 *
 * GPIO ownership and the board-specific AT32 ADC channel order live here.
 * ADC clocking, calibration, triggering and DMA remain owned by the native
 * mcpwm_foc AT32 module. As in the official board file, PB10/PB11 are remuxed
 * between USART3 and I2C2 when an application starts or stops I2C.
 */

#include "ch.h"
#include "hal.h"
#include "hw_72_240DHP.h"

#include "at32f435_437_adc.h"

#define HW_OUTPUT_MODE (PAL_AT32_MODE_OUTPUT | PAL_AT32_OTYPE_PUSHPULL | \
						PAL_AT32_DRIVE_MODERATE | PAL_AT32_PULL_NONE)
#define HW_ANALOG_MODE (PAL_AT32_MODE_ANALOG | PAL_AT32_PULL_NONE)

/* Variables */
static volatile bool i2c_running = false;

/* Keep the official VESC board-level configuration shape. */
static const I2CConfig i2cfg = {
	OPMODE_I2C,
	100000,
	STD_DUTY_CYCLE};

static void configure_output_low(ioportid_t port, uint32_t pin)
{
	/* Preload the output latch before changing the pin direction. */
	palClearPad(port, pin);
	palSetPadMode(port, pin, HW_OUTPUT_MODE);
}

void hw_init_gpio(void)
{
	configure_output_low(LED_GREEN_GPIO, LED_GREEN_PIN);
	configure_output_low(LED_RED_GPIO, LED_RED_PIN);
	configure_output_low(GPIOD, 2U);
	configure_output_low(PHASE_FILTER_GPIO, PHASE_FILTER_PIN);

	palSetPadMode(HW_HALL_ENC_GPIO1, HW_HALL_ENC_PIN1,
				  PAL_MODE_INPUT_PULLUP);
	palSetPadMode(HW_HALL_ENC_GPIO2, HW_HALL_ENC_PIN2,
				  PAL_MODE_INPUT_PULLUP);
	palSetPadMode(HW_HALL_ENC_GPIO3, HW_HALL_ENC_PIN3,
				  PAL_MODE_INPUT_PULLUP);

	palSetPadMode(GPIOA, 0U, HW_ANALOG_MODE);
	palSetPadMode(GPIOA, 1U, HW_ANALOG_MODE);
	palSetPadMode(GPIOA, 2U, HW_ANALOG_MODE);
	palSetPadMode(GPIOA, 3U, HW_ANALOG_MODE);
	palSetPadMode(GPIOA, 5U, HW_ANALOG_MODE);
	palSetPadMode(GPIOA, 6U, HW_ANALOG_MODE);
	palSetPadMode(GPIOC, 0U, HW_ANALOG_MODE);
	palSetPadMode(GPIOC, 1U, HW_ANALOG_MODE);
	palSetPadMode(GPIOC, 2U, HW_ANALOG_MODE);
	palSetPadMode(GPIOC, 3U, HW_ANALOG_MODE);
	palSetPadMode(GPIOC, 4U, HW_ANALOG_MODE);

	palSetPadMode(HW_CANRX_PORT, HW_CANRX_PIN,
				  PAL_AT32_MODE_MUX | PAL_AT32_OTYPE_PUSHPULL |
					  PAL_AT32_DRIVE_STRONGER | PAL_AT32_PULL_UP |
					  PAL_AT32_MUX(HW_CAN_GPIO_AF));
	palSetPadMode(HW_CANTX_PORT, HW_CANTX_PIN,
				  PAL_AT32_MODE_MUX | PAL_AT32_OTYPE_PUSHPULL |
					  PAL_AT32_DRIVE_STRONGER | PAL_AT32_PULL_NONE |
					  PAL_AT32_MUX(HW_CAN_GPIO_AF));
}

void hw_setup_adc_channels(void)
{
	/*
	 * The BLDC independent-DMA path repacks each ADC sequence in rank order:
	 * rank 1 ADC1/2/3 -> ADC_Value[0..2], rank 2 -> [3..5], etc.
	 */
	adc_ordinary_channel_set(ADC1, ADC_CHANNEL_0, 1U,
							 ADC_SAMPLETIME_12_5); /* SENS1 */
	adc_ordinary_channel_set(ADC1, ADC_CHANNEL_10, 2U,
							 ADC_SAMPLETIME_12_5); /* CURR1 */
	adc_ordinary_channel_set(ADC1, ADC_CHANNEL_5, 3U,
							 ADC_SAMPLETIME_12_5); /* ADC_EXT1 */
	adc_ordinary_channel_set(ADC1, ADC_CHANNEL_17, 4U,
							 ADC_SAMPLETIME_12_5); /* internal Vref */

	adc_ordinary_channel_set(ADC2, ADC_CHANNEL_1, 1U,
							 ADC_SAMPLETIME_12_5); /* SENS2 */
	adc_ordinary_channel_set(ADC2, ADC_CHANNEL_11, 2U,
							 ADC_SAMPLETIME_12_5); /* CURR2 */
	adc_ordinary_channel_set(ADC2, ADC_CHANNEL_6, 3U,
							 ADC_SAMPLETIME_12_5); /* ADC_EXT2 */
	adc_ordinary_channel_set(ADC2, ADC_CHANNEL_14, 4U,
							 ADC_SAMPLETIME_12_5); /* TEMP_MOTOR */

	adc_ordinary_channel_set(ADC3, ADC_CHANNEL_2, 1U,
							 ADC_SAMPLETIME_12_5); /* SENS3 */
	adc_ordinary_channel_set(ADC3, ADC_CHANNEL_12, 2U,
							 ADC_SAMPLETIME_12_5); /* CURR3 */
	adc_ordinary_channel_set(ADC3, ADC_CHANNEL_3, 3U,
							 ADC_SAMPLETIME_12_5); /* TEMP_MOS */
	adc_ordinary_channel_set(ADC3, ADC_CHANNEL_13, 4U,
							 ADC_SAMPLETIME_12_5); /* VIN_SENS */

	/* Preserve the original three-rank current preempt sequences. */
	adc_preempt_channel_length_set(ADC1, HW_ADC_INJ_CHANNELS);
	adc_preempt_channel_length_set(ADC2, HW_ADC_INJ_CHANNELS);
	adc_preempt_channel_length_set(ADC3, HW_ADC_INJ_CHANNELS);
	for (uint8_t rank = 1U; rank <= HW_ADC_INJ_CHANNELS; rank++)
	{
		adc_preempt_channel_set(ADC1, ADC_CHANNEL_10, rank,
								ADC_SAMPLETIME_12_5);
		adc_preempt_channel_set(ADC2, ADC_CHANNEL_11, rank,
								ADC_SAMPLETIME_12_5);
		adc_preempt_channel_set(ADC3, ADC_CHANNEL_12, rank,
								ADC_SAMPLETIME_12_5);
	}
}

void hw_start_i2c(void)
{
	i2cAcquireBus(&HW_I2C_DEV);

	if (!i2c_running)
	{
		palSetPadMode(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN,
					  PAL_AT32_MODE_MUX |
						  PAL_AT32_OTYPE_OPENDRAIN |
						  PAL_AT32_DRIVE_MODERATE |
						  PAL_AT32_PULL_UP |
						  PAL_AT32_MUX(HW_I2C_GPIO_AF));
		palSetPadMode(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN,
					  PAL_AT32_MODE_MUX |
						  PAL_AT32_OTYPE_OPENDRAIN |
						  PAL_AT32_DRIVE_MODERATE |
						  PAL_AT32_PULL_UP |
						  PAL_AT32_MUX(HW_I2C_GPIO_AF));

		i2cStart(&HW_I2C_DEV, &i2cfg);
		i2c_running = true;
	}

	i2cReleaseBus(&HW_I2C_DEV);
}

void hw_stop_i2c(void)
{
	i2cAcquireBus(&HW_I2C_DEV);

	if (i2c_running)
	{
		palSetPadMode(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN, PAL_MODE_INPUT);
		palSetPadMode(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN, PAL_MODE_INPUT);

		i2cStop(&HW_I2C_DEV);
		i2c_running = false;
	}

	i2cReleaseBus(&HW_I2C_DEV);
}

/**
 * Try to restore the I2C bus.
 *
 * This follows the upstream 72_240DHP recovery sequence. The only platform
 * change is the PAL mode encoding used by the AT32 GPIO backend.
 */
void hw_try_restore_i2c(void)
{
	if (i2c_running)
	{
		i2cAcquireBus(&HW_I2C_DEV);

		palSetPadMode(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN,
					  PAL_AT32_MODE_OUTPUT |
						  PAL_AT32_OTYPE_OPENDRAIN |
						  PAL_AT32_DRIVE_MODERATE |
						  PAL_AT32_PULL_UP);

		palSetPadMode(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN,
					  PAL_AT32_MODE_OUTPUT |
						  PAL_AT32_OTYPE_OPENDRAIN |
						  PAL_AT32_DRIVE_MODERATE |
						  PAL_AT32_PULL_UP);

		palSetPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
		palSetPad(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN);

		chThdSleep(1);

		for (int i = 0; i < 16; i++)
		{
			palClearPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
			chThdSleep(1);
			palSetPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
			chThdSleep(1);
		}

		/* Generate a START followed by a STOP condition. */
		palClearPad(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN);
		chThdSleep(1);
		palClearPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
		chThdSleep(1);
		palSetPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
		chThdSleep(1);
		palSetPad(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN);

		palSetPadMode(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN,
					  PAL_AT32_MODE_MUX |
						  PAL_AT32_OTYPE_OPENDRAIN |
						  PAL_AT32_DRIVE_MODERATE |
						  PAL_AT32_PULL_UP |
						  PAL_AT32_MUX(HW_I2C_GPIO_AF));

		palSetPadMode(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN,
					  PAL_AT32_MODE_MUX |
						  PAL_AT32_OTYPE_OPENDRAIN |
						  PAL_AT32_DRIVE_MODERATE |
						  PAL_AT32_PULL_UP |
						  PAL_AT32_MUX(HW_I2C_GPIO_AF));

		HW_I2C_DEV.state = I2C_STOP;
		i2cStart(&HW_I2C_DEV, &i2cfg);

		i2cReleaseBus(&HW_I2C_DEV);
	}
}
