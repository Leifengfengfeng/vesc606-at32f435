/* ChibiOS board hooks for 72_240DHP on AT32F435RGT7. */

#include "hal.h"
#include "hw_72_240DHP.h"

#if HAL_USE_PAL || defined(__DOXYGEN__)
/* Keep every GPIO in reset state; boardInit changes only PB5/PB10/PB11. */
const PALConfig pal_default_config = {
	0U,
	{{0U, 0U, 0U, 0U, 0U, 0U, 0U}}
};
#endif

void __early_init(void) {
	SystemInit();
	at32_clock_init();
}

void boardInit(void) {
	/* Only the status LED is enabled. PB7 and every power pin stay inputs. */
	palClearPad(LED_GREEN_GPIO, LED_GREEN_PIN);
	palSetPadMode(LED_GREEN_GPIO, LED_GREEN_PIN,
		PAL_AT32_MODE_OUTPUT | PAL_AT32_OTYPE_PUSHPULL |
		PAL_AT32_DRIVE_MODERATE | PAL_AT32_PULL_NONE);

	/* USART3: PB10 TX and PB11 RX, mux 7, idle-high with pull-ups. */
	palSetPad(HW_UART_TX_PORT, HW_UART_TX_PIN);
	palSetPad(HW_UART_RX_PORT, HW_UART_RX_PIN);
	palSetPadMode(HW_UART_TX_PORT, HW_UART_TX_PIN,
		PAL_AT32_MODE_MUX | PAL_AT32_OTYPE_PUSHPULL |
		PAL_AT32_DRIVE_STRONGER | PAL_AT32_PULL_UP |
		PAL_AT32_MUX(HW_UART_GPIO_AF));
	palSetPadMode(HW_UART_RX_PORT, HW_UART_RX_PIN,
		PAL_AT32_MODE_MUX | PAL_AT32_OTYPE_PUSHPULL |
		PAL_AT32_DRIVE_STRONGER | PAL_AT32_PULL_UP |
		PAL_AT32_MUX(HW_UART_GPIO_AF));
}
