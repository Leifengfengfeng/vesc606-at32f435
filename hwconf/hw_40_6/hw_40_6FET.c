/*
    Copyright 2018 Benjamin Vedder  benjamin@vedder.se

    This file is part of the VESC firmware.

    The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.
*/

#include "hw.h"

#include "ch.h"
#include "hal.h"
#include "at32f435_437_conf.h"

#define HW_OUTPUT_MODE (PAL_AT32_MODE_OUTPUT | PAL_AT32_OTYPE_PUSHPULL | \
		PAL_AT32_DRIVE_MODERATE | PAL_AT32_PULL_NONE)
#define HW_ANALOG_MODE (PAL_AT32_MODE_ANALOG | PAL_AT32_PULL_NONE)
#define HW_I2C_MUX_MODE (PAL_AT32_MODE_MUX | PAL_AT32_OTYPE_OPENDRAIN | \
		PAL_AT32_DRIVE_MODERATE | PAL_AT32_PULL_UP | \
		PAL_AT32_MUX(HW_I2C_GPIO_AF))
#define HW_I2C_GPIO_MODE (PAL_AT32_MODE_OUTPUT | PAL_AT32_OTYPE_OPENDRAIN | \
		PAL_AT32_DRIVE_MODERATE | PAL_AT32_PULL_UP)

static volatile bool i2c_running = false;

static const I2CConfig i2cfg = {
	OPMODE_I2C,
	100000,
	STD_DUTY_CYCLE
};

static void configure_output_low(ioportid_t port, uint32_t pin) {
	palClearPad(port, pin);
	palSetPadMode(port, pin, HW_OUTPUT_MODE);
}

void hw_init_gpio(void) {
	configure_output_low(LED_GREEN_GPIO, LED_GREEN_PIN);
	configure_output_low(LED_RED_GPIO, LED_RED_PIN);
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
}

void hw_setup_adc_channels(void) {
	/* hw_40_6 swaps the first two phase-voltage ADC inputs. */
	adc_ordinary_channel_set(ADC1, ADC_CHANNEL_1, 1U,
		ADC_SAMPLETIME_12_5);
	adc_ordinary_channel_set(ADC1, ADC_CHANNEL_10, 2U,
		ADC_SAMPLETIME_12_5);
	adc_ordinary_channel_set(ADC1, ADC_CHANNEL_5, 3U,
		ADC_SAMPLETIME_12_5);
	adc_ordinary_channel_set(ADC1, ADC_CHANNEL_17, 4U,
		ADC_SAMPLETIME_12_5);

	adc_ordinary_channel_set(ADC2, ADC_CHANNEL_0, 1U,
		ADC_SAMPLETIME_12_5);
	adc_ordinary_channel_set(ADC2, ADC_CHANNEL_11, 2U,
		ADC_SAMPLETIME_12_5);
	adc_ordinary_channel_set(ADC2, ADC_CHANNEL_6, 3U,
		ADC_SAMPLETIME_12_5);
	adc_ordinary_channel_set(ADC2, ADC_CHANNEL_14, 4U,
		ADC_SAMPLETIME_12_5);

	adc_ordinary_channel_set(ADC3, ADC_CHANNEL_2, 1U,
		ADC_SAMPLETIME_12_5);
	adc_ordinary_channel_set(ADC3, ADC_CHANNEL_12, 2U,
		ADC_SAMPLETIME_12_5);
	adc_ordinary_channel_set(ADC3, ADC_CHANNEL_3, 3U,
		ADC_SAMPLETIME_12_5);
	adc_ordinary_channel_set(ADC3, ADC_CHANNEL_13, 4U,
		ADC_SAMPLETIME_12_5);

	adc_preempt_channel_length_set(ADC1, HW_ADC_INJ_CHANNELS);
	adc_preempt_channel_length_set(ADC2, HW_ADC_INJ_CHANNELS);
	adc_preempt_channel_length_set(ADC3, HW_ADC_INJ_CHANNELS);
	for (uint8_t rank = 1U; rank <= HW_ADC_INJ_CHANNELS; rank++) {
		adc_preempt_channel_set(ADC1, ADC_CHANNEL_10, rank,
			ADC_SAMPLETIME_12_5);
		adc_preempt_channel_set(ADC2, ADC_CHANNEL_11, rank,
			ADC_SAMPLETIME_12_5);
		adc_preempt_channel_set(ADC3, ADC_CHANNEL_12, rank,
			ADC_SAMPLETIME_12_5);
	}
}

void hw_start_i2c(void) {
	i2cAcquireBus(&HW_I2C_DEV);

	if (!i2c_running) {
		palSetPadMode(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN, HW_I2C_MUX_MODE);
		palSetPadMode(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN, HW_I2C_MUX_MODE);
		i2cStart(&HW_I2C_DEV, &i2cfg);
		i2c_running = true;
	}

	i2cReleaseBus(&HW_I2C_DEV);
}

void hw_stop_i2c(void) {
	i2cAcquireBus(&HW_I2C_DEV);

	if (i2c_running) {
		palSetPadMode(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN, PAL_MODE_INPUT);
		palSetPadMode(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN, PAL_MODE_INPUT);
		i2cStop(&HW_I2C_DEV);
		i2c_running = false;
	}

	i2cReleaseBus(&HW_I2C_DEV);
}

void hw_try_restore_i2c(void) {
	if (!i2c_running) {
		return;
	}

	i2cAcquireBus(&HW_I2C_DEV);
	palSetPadMode(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN, HW_I2C_GPIO_MODE);
	palSetPadMode(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN, HW_I2C_GPIO_MODE);
	palSetPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
	palSetPad(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN);
	chThdSleep(1);

	for (int i = 0; i < 16; i++) {
		palClearPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
		chThdSleep(1);
		palSetPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
		chThdSleep(1);
	}

	palClearPad(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN);
	chThdSleep(1);
	palClearPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
	chThdSleep(1);
	palSetPad(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN);
	chThdSleep(1);
	palSetPad(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN);

	palSetPadMode(HW_I2C_SCL_PORT, HW_I2C_SCL_PIN, HW_I2C_MUX_MODE);
	palSetPadMode(HW_I2C_SDA_PORT, HW_I2C_SDA_PIN, HW_I2C_MUX_MODE);
	HW_I2C_DEV.state = I2C_STOP;
	i2cStart(&HW_I2C_DEV, &i2cfg);
	i2cReleaseBus(&HW_I2C_DEV);
}
