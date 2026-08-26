/*
	AT32F435 native OTGFS1 CDC foundation.

	The controller and CDC class are the Artery Firmware Library V2.2.6
	implementations. This module supplies ChibiOS-safe clock, GPIO, vector and
	worker-thread integration. It deliberately does not reuse the STM32 OTG LLD.
*/

#include "ch.h"
#include "hal.h"

#include "comm_usb_at32.h"
#include "timer.h"

#include "at32f435_437_conf.h"
#include "cdc_class.h"
#include "cdc_desc.h"
#include "usb_core.h"
#include "usbd_int.h"

#include <string.h>

#define USB_PIN_MODE (PAL_AT32_MODE_MUX | PAL_AT32_OTYPE_PUSHPULL | \
	PAL_AT32_DRIVE_STRONGER | PAL_AT32_PULL_NONE | PAL_AT32_MUX(10U))

#define USB_STATUS_CLOCK_SOURCE    (1U << 0U)
#define USB_STATUS_PERIPHERAL      (1U << 1U)
#define USB_STATUS_GPIO            (1U << 2U)
#define USB_STATUS_CORE            (1U << 3U)
#define USB_STATUS_GLOBAL_IRQ      (1U << 4U)
#define USB_STATUS_IRQ_MASK        (1U << 5U)
#define USB_STATUS_NVIC            (1U << 6U)
#define USB_STATUS_THREAD          (1U << 7U)

static THD_WORKING_AREA(usb_thread_wa, 768U);
static otg_core_type usb_core_state;
static uint8_t usb_rx_buffer[USBD_CDC_OUT_MAXPACKET_SIZE];
static uint8_t usb_tx_buffer[USBD_CDC_IN_MAXPACKET_SIZE];
static thread_t *usb_thread_ptr;

volatile uint32_t at32_usb_irq_count;
volatile uint32_t at32_usb_connection_state;
volatile uint32_t at32_usb_configured_count;
volatile uint32_t at32_usb_rx_bytes;
volatile uint32_t at32_usb_tx_bytes;
volatile uint32_t at32_usb_echo_frames;
volatile uint32_t at32_usb_tx_busy_count;

static bool pin_is_usb_mux(uint32_t pin) {
	uint32_t mode = (GPIOA->cfgr >> (pin * 2U)) & 3U;
	uint32_t mux = (GPIOA->muxh >> ((pin - 8U) * 4U)) & 15U;

	return (mode == GPIO_MODE_MUX) && (mux == GPIO_MUX_10);
}

static THD_FUNCTION(usb_thread, arg) {
	uint32_t previous_state = USB_CONN_STATE_DEFAULT;

	(void)arg;
	chRegSetThreadName("AT32 USB CDC");

	while (true) {
		uint32_t state = (uint32_t)usbd_connect_state_get(&usb_core_state.dev);
		uint16_t received;

		at32_usb_connection_state = state;
		if ((state == USB_CONN_STATE_CONFIGURED) &&
			(previous_state != USB_CONN_STATE_CONFIGURED)) {
			at32_usb_configured_count++;
		}
		previous_state = state;

		if (state == USB_CONN_STATE_CONFIGURED) {
			received = usb_vcp_get_rxdata(&usb_core_state.dev,
				usb_rx_buffer);
			if (received > 0U) {
				at32_usb_rx_bytes += received;
				memcpy(usb_tx_buffer, usb_rx_buffer, received);
				if (usb_vcp_send_data(&usb_core_state.dev,
						usb_tx_buffer, received) == SUCCESS) {
					at32_usb_tx_bytes += received;
					at32_usb_echo_frames++;
				} else {
					at32_usb_tx_busy_count++;
				}
			}
		}

		chThdSleepMilliseconds(1U);
	}
}

bool comm_usb_at32_init(void) {
	crm_usb_clock_source_select(CRM_USB_CLOCK_SOURCE_PLL);
	crm_usb_clock_div_set(CRM_USB_DIV_6);

	palSetPadMode(GPIOA, 11U, USB_PIN_MODE);
	palSetPadMode(GPIOA, 12U, USB_PIN_MODE);

	crm_periph_clock_enable(CRM_OTGFS1_PERIPH_CLOCK, TRUE);
	crm_periph_reset(CRM_OTGFS1_PERIPH_RESET, TRUE);
	crm_periph_reset(CRM_OTGFS1_PERIPH_RESET, FALSE);

	/* Keep the NVIC line masked until the complete device object is valid. */
	nvicDisableVector(OTGFS1_IRQn);
	if (usbd_init(&usb_core_state, USB_FULL_SPEED_CORE_ID, USB_ID,
			&cdc_class_handler, &cdc_desc_handler) != USB_OK) {
		return false;
	}
	nvicEnableVector(OTGFS1_IRQn, AT32_USB_OTGFS1_IRQ_PRIORITY);

	usb_thread_ptr = chThdCreateStatic(usb_thread_wa, sizeof(usb_thread_wa),
		NORMALPRIO, usb_thread, NULL);
	return usb_thread_ptr != NULL;
}

uint32_t comm_usb_at32_hardware_status(void) {
	uint32_t status = 0U;
	const uint32_t required_interrupts = USB_OTG_RXFLVL_INT |
		USB_OTG_USBRST_INT | USB_OTG_ENUMDONE_INT |
		USB_OTG_IEPT_INT | USB_OTG_OEPT_INT;

	if ((CRM->misc1_bit.hick_to_usb == 0U) &&
		(CRM->misc2_bit.usbdiv == CRM_USB_DIV_6)) {
		status |= USB_STATUS_CLOCK_SOURCE;
	}
	if (CRM->ahben2_bit.otgfs1en != 0U) {
		status |= USB_STATUS_PERIPHERAL;
	}
	if (pin_is_usb_mux(11U) && pin_is_usb_mux(12U)) {
		status |= USB_STATUS_GPIO;
	}
	if ((usb_core_state.usb_reg == OTG1_GLOBAL) &&
		(usb_core_state.dev.usb_reg == OTG1_GLOBAL)) {
		status |= USB_STATUS_CORE;
	}
	if (OTG1_GLOBAL->gahbcfg_bit.glbintmsk != 0U) {
		status |= USB_STATUS_GLOBAL_IRQ;
	}
	if ((OTG1_GLOBAL->gintmsk & required_interrupts) ==
			required_interrupts) {
		status |= USB_STATUS_IRQ_MASK;
	}
	if (NVIC_GetEnableIRQ(OTGFS1_IRQn) != 0U) {
		status |= USB_STATUS_NVIC;
	}
	if (usb_thread_ptr != NULL) {
		status |= USB_STATUS_THREAD;
	}

	return status;
}

void comm_usb_at32_disconnect(void) {
	nvicDisableVector(OTGFS1_IRQn);
	usbd_disconnect(&usb_core_state.dev);
}

OSAL_IRQ_HANDLER(Vector14C) {
	OSAL_IRQ_PROLOGUE();
	at32_usb_irq_count++;
	usbd_irq_handler(&usb_core_state);
	OSAL_IRQ_EPILOGUE();
}

void usb_delay_ms(uint32_t ms) {
	timer_sleep((float)ms / 1000.0f);
}

void usb_delay_us(uint32_t us) {
	timer_sleep((float)us / 1000000.0f);
}
