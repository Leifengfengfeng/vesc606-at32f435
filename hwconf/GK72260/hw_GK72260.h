/*
    Copyright 2018 Benjamin Vedder	benjamin@vedder.se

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

#ifndef HW_GK72260_H_
#define HW_GK72260_H_

#define HW_NAME "GK72260V1"
#define QMLUI_SOURCE_APP "qmlui/app/qmlui_motor_gongkuang.c"
#define QMLUI_HEADER_APP "qmlui/app/qmlui_motor_gongkuang.h"
// Disable CAN bus (PB8/PB9 used for other functions)
#define HW_HAS_NO_CAN

// HW properties
#define HW_HAS_PHASE_SHUNTS
#define HW_HAS_PHASE_FILTERS

// Macros
#define LED_GREEN_GPIO GPIOC
#define LED_GREEN_PIN 13
// #define LED_RED_GPIO			GPIOB
// #define LED_RED_PIN				7

#define LED_GREEN_ON() palSetPad(LED_GREEN_GPIO, LED_GREEN_PIN)
#define LED_GREEN_OFF() palClearPad(LED_GREEN_GPIO, LED_GREEN_PIN)
// #define LED_RED_ON()			palSetPad(LED_RED_GPIO, LED_RED_PIN)
// #define LED_RED_OFF()			palClearPad(LED_RED_GPIO, LED_RED_PIN)
#define LED_RED_ON()
#define LED_RED_OFF()

#define PHASE_FILTER_GPIO GPIOC
#define PHASE_FILTER_PIN 9
#define PHASE_FILTER_ON() palSetPad(PHASE_FILTER_GPIO, PHASE_FILTER_PIN)
#define PHASE_FILTER_OFF() palClearPad(PHASE_FILTER_GPIO, PHASE_FILTER_PIN)

#define CURRENT_FILTER_ON() palSetPad(GPIOD, 2)
#define CURRENT_FILTER_OFF() palClearPad(GPIOD, 2)
/*
#define AUX_GPIO				GPIOC
#define AUX_PIN					12
#define AUX_ON()				palSetPad(AUX_GPIO, AUX_PIN)
#define AUX_OFF()				palClearPad(AUX_GPIO, AUX_PIN)
*/
/*
 * ADC Vector
 *
 * 0  (1):	IN0		SENS1
 * 1  (2):	IN1		SENS2
 * 2  (3):	IN2		SENS3
 * 3  (1):	IN10	CURR1
 * 4  (2):	IN11	CURR2
 * 5  (3):	IN12	CURR3
 * 6  (1):	IN5		ADC_EXT1
 * 7  (2):	IN6		ADC_EXT2
 * 8  (3):	IN3		TEMP_MOS
 * 9 (3):	Vrefint
 * 10  (1):	IN14	TEMP_MOTOR
 * 11 (2):	IN13    AN_IN
 */

#define HW_ADC_CHANNELS 12
#define HW_ADC_INJ_CHANNELS 3
#define HW_ADC_NBR_CONV 4

// ADC Indexes
// Remapped: Physical VW sampling appears as UV to code
// Physical hardware: CURR2=V, CURR3=W, PWM CH1=U CH2=V CH3=W
// Software reads: curr0=V(ADC_Value[4]), curr1=W(ADC_Value[5]), curr2=-(V+W)=U
// Voltage mapping to match: SENS1→V, SENS2→W, SENS3→U
#define ADC_IND_SENS1 0 // Physical SENS2(V) -> logical U (to match curr2)
#define ADC_IND_SENS2 1 // Physical SENS3(W) -> logical V (to match curr0)
#define ADC_IND_SENS3 2 // Physical SENS1(U) -> logical W (to match curr1)
#define ADC_IND_CURR1 4 // Read ADC_Value[4] = physical CURR2 = V phase
#define ADC_IND_CURR2 5 // Read ADC_Value[5] = physical CURR3 = W phase
#define ADC_IND_CURR3 3 // Not used in 2-shunt
#define ADC_IND_EXT 6
#define ADC_IND_EXT2 7
#define ADC_IND_TEMP_MOS 8
#define ADC_IND_VREFINT 9
#define ADC_IND_TEMP_MOTOR 10
#define ADC_IND_VIN_SENS 11

// ADC macros and settings

// Component parameters (can be overridden)
#ifndef V_REG
#define V_REG 3.30
#endif
#ifndef VIN_R1
#define VIN_R1 68000.0
#endif
#ifndef VIN_R2
#define VIN_R2 2000.0
#endif
#ifndef CURRENT_AMP_GAIN
#define CURRENT_AMP_GAIN 0.001
#endif
#ifndef CURRENT_SHUNT_RES
#define CURRENT_SHUNT_RES 4.125 // 0.0004638 for ACS758-200B
#endif

// Input voltage
#define GET_INPUT_VOLTAGE() ((V_REG / 4095.0) * (float)ADC_Value[ADC_IND_VIN_SENS] * ((VIN_R1 + VIN_R2) / VIN_R2))

// NTC Termistors (low-side NTC in a divider with 10k high-side resistor)
// For low-side NTC: R_ntc = R_ref * Vout / (Vref - Vout)
// Using ADC counts (0..4095): R_ntc = R_ref * adc_val / (4095 - adc_val)

// Minimal macro implementation (matches original style, low-side NTC)
#define NTC_RES(adc_val) ((10000.0 * (adc_val)) / (4095.0 - (adc_val)))
#define NTC_TEMP(adc_ind) (1.0 / ((logf(NTC_RES(ADC_Value[adc_ind]) / 10000.0) / 3950.0) + (1.0 / 298.15)) - 273.15)

#define NTC_RES_MOTOR(adc_val) (10000.0 / ((4095.0 / (float)adc_val) - 1.0)) // Motor temp sensor on low side
#define NTC_TEMP_MOTOR(beta) (1.0 / ((logf(NTC_RES_MOTOR(ADC_Value[ADC_IND_TEMP_MOTOR]) / 10000.0) / beta) + (1.0 / 298.15)) - 273.15)

// Voltage on ADC channel
#define ADC_VOLTS(ch) ((float)ADC_Value[ch] / 4096.0 * V_REG)

// COMM-port ADC GPIOs
#define HW_ADC_EXT_GPIO GPIOA
#define HW_ADC_EXT_PIN 5
#define HW_ADC_EXT2_GPIO GPIOA
#define HW_ADC_EXT2_PIN 6

// UART Peripheral
#define HW_UART_DEV SD3
#define HW_UART_GPIO_AF GPIO_AF_USART3
#define HW_UART_TX_PORT GPIOB
#define HW_UART_TX_PIN 10
#define HW_UART_RX_PORT GPIOB
#define HW_UART_RX_PIN 11

// Permanent UART Peripheral (for NRF52)
#define HW_UART_P_BAUD 115200
#define HW_UART_P_DEV SD4
#define HW_UART_P_GPIO_AF GPIO_AF_UART4
#define HW_UART_P_TX_PORT GPIOC
#define HW_UART_P_TX_PIN 10
#define HW_UART_P_RX_PORT GPIOC
#define HW_UART_P_RX_PIN 11

// ICU Peripheral for servo decoding (not used on this board, but defined for compilation)
#define HW_USE_SERVO_TIM4
#define HW_ICU_TIMER TIM4
#define HW_ICU_TIM_CLK_EN() RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE)
#define HW_ICU_DEV ICUD4
#define HW_ICU_CHANNEL ICU_CHANNEL_1
#define HW_ICU_GPIO_AF GPIO_AF_TIM4
#define HW_ICU_GPIO GPIOB
#define HW_ICU_PIN 6

// I2C Peripheral
#define HW_I2C_DEV I2CD2
#define HW_I2C_GPIO_AF GPIO_AF_I2C2
#define HW_I2C_SCL_PORT GPIOB
#define HW_I2C_SCL_PIN 10
#define HW_I2C_SDA_PORT GPIOB
#define HW_I2C_SDA_PIN 11

// Hall/encoder pins
#define HW_HALL_ENC_GPIO1 GPIOC
#define HW_HALL_ENC_PIN1 6
#define HW_HALL_ENC_GPIO2 GPIOC
#define HW_HALL_ENC_PIN2 7
#define HW_HALL_ENC_GPIO3 GPIOC
#define HW_HALL_ENC_PIN3 8
#define HW_ENC_TIM TIM3
#define HW_ENC_TIM_AF GPIO_AF_TIM3
#define HW_ENC_TIM_CLK_EN() RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE)
#define HW_ENC_EXTI_PORTSRC EXTI_PortSourceGPIOC
#define HW_ENC_EXTI_PINSRC EXTI_PinSource8
#define HW_ENC_EXTI_CH EXTI9_5_IRQn
#define HW_ENC_EXTI_LINE EXTI_Line8
#define HW_ENC_EXTI_ISR_VEC EXTI9_5_IRQHandler
#define HW_ENC_TIM_ISR_CH TIM3_IRQn
#define HW_ENC_TIM_ISR_VEC TIM3_IRQHandler

// SPI pins
#define HW_SPI_DEV SPID1
#define HW_SPI_GPIO_AF GPIO_AF_SPI1
#define HW_SPI_PORT_NSS GPIOA
#define HW_SPI_PIN_NSS 4
#define HW_SPI_PORT_SCK GPIOA
#define HW_SPI_PIN_SCK 5
#define HW_SPI_PORT_MOSI GPIOA
#define HW_SPI_PIN_MOSI 7
#define HW_SPI_PORT_MISO GPIOA
#define HW_SPI_PIN_MISO 6

// #define BMI160_SDA_GPIO			GPIOB
// #define BMI160_SDA_PIN			4
// #define BMI160_SCL_GPIO			GPIOB
// #define BMI160_SCL_PIN			12
// #define IMU_FLIP

// NRF SWD
#define NRF5x_SWDIO_GPIO GPIOA
#define NRF5x_SWDIO_PIN 15
#define NRF5x_SWCLK_GPIO GPIOB
#define NRF5x_SWCLK_PIN 3

// Measurement macros
// Note: These follow the remapped ADC indices above
#define ADC_V_L1 ADC_Value[ADC_IND_SENS1] // Logical U (physical V)
#define ADC_V_L2 ADC_Value[ADC_IND_SENS2] // Logical V (physical W)
#define ADC_V_L3 ADC_Value[ADC_IND_SENS3] // Logical W (physical U)
#define ADC_V_ZERO (ADC_Value[ADC_IND_VIN_SENS] / 2)

// Macros
#define READ_HALL1() palReadPad(HW_HALL_ENC_GPIO1, HW_HALL_ENC_PIN1)
#define READ_HALL2() palReadPad(HW_HALL_ENC_GPIO2, HW_HALL_ENC_PIN2)
#define READ_HALL3() palReadPad(HW_HALL_ENC_GPIO3, HW_HALL_ENC_PIN3)

// Override dead time. See the stm32f4 reference manual for calculating this value.
#define HW_DEAD_TIME_NSEC 600.0

// Default setting overrides
#ifndef MCCONF_FOC_DT_US
#define MCCONF_FOC_DT_US 0.6 // Microseconds for dead time compensation
#endif
#ifndef MCCONF_L_MIN_VOLTAGE
#define MCCONF_L_MIN_VOLTAGE 12.0 // Minimum input voltage
#endif
#ifndef MCCONF_L_MAX_VOLTAGE
#define MCCONF_L_MAX_VOLTAGE 85.0 // Maximum input voltage
#endif
#ifndef MCCONF_DEFAULT_MOTOR_TYPE
#define MCCONF_DEFAULT_MOTOR_TYPE MOTOR_TYPE_FOC
#endif
#ifndef MCCONF_FOC_F_SW
#define MCCONF_FOC_F_SW 8000.0
#endif
#ifndef MCCONF_L_MAX_ABS_CURRENT
#define MCCONF_L_MAX_ABS_CURRENT 320.0 // The maximum absolute current above which a fault is generated
#endif
#ifndef MCCONF_L_CURRENT_MAX
#define MCCONF_L_CURRENT_MAX 240.0 // Current limit in Amperes (Upper)
#endif
#ifndef MCCONF_L_CURRENT_MIN
#define MCCONF_L_CURRENT_MIN -240.0 // Current limit in Amperes (Lower)
#endif
#ifndef MCCONF_L_MAX_DUTY
#define MCCONF_L_MAX_DUTY 0.99 // Maximum duty cycle
#endif
#ifndef MCCONF_FOC_SAMPLE_HIGH_CURRENT
#define MCCONF_FOC_SAMPLE_HIGH_CURRENT true // High current sampling mode (requires three shunts)
#endif
#ifndef MCCONF_FOC_SAMPLE_V0_V7
#define MCCONF_FOC_SAMPLE_V0_V7 true // Run control loop in both v0 and v7 (requires phase shunts)
#endif
#ifndef MCCONF_L_IN_CURRENT_MAX
#define MCCONF_L_IN_CURRENT_MAX 150.0 // Input current limit in Amperes (Upper)
#endif
#ifndef MCCONF_L_IN_CURRENT_MIN
#define MCCONF_L_IN_CURRENT_MIN -150.0 // Input current limit in Amperes (Lower)
#endif

// Setting limits
#define HW_LIM_CURRENT -280.0, 280.0
#define HW_LIM_CURRENT_IN -100.0, 100.0
#define HW_LIM_CURRENT_ABS 0.0, 300.0
#define HW_LIM_VIN 8.0, 88.0
#define HW_LIM_ERPM -200e3, 200e3
#define HW_LIM_DUTY_MIN 0.0, 0.1
#define HW_LIM_DUTY_MAX 0.1, 1.0
#define HW_LIM_TEMP_FET -40.0, 90.0

#endif /* HW_72_240_H_ */
