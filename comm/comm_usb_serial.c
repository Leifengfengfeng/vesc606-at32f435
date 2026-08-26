/*
	Copyright 2016 Benjamin Vedder

	AT32F435 port of the existing VESC USB serial transport.

	The original STM32/ChibiOS USB descriptors and USBDriver calls have been
	replaced inside this module with the Artery Firmware Library V2.2.6
	OTGFS1 CDC device stack. The SDU1 stream contract used by comm_usb.c is
	preserved, so packet framing and command dispatch stay in the VESC modules.
*/

#include "ch.h"
#include "hal.h"

#include "comm_usb_serial.h"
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
#define USB_STATUS_STREAM          (1U << 7U)

static size_t usb_stream_write(void *instance, const uint8_t *data, size_t len);
static size_t usb_stream_read(void *instance, uint8_t *data, size_t len);
static msg_t usb_stream_put(void *instance, uint8_t byte);
static msg_t usb_stream_get(void *instance);
static msg_t usb_stream_put_timeout(void *instance, uint8_t byte,
	systime_t timeout);
static msg_t usb_stream_get_timeout(void *instance, systime_t timeout);
static size_t usb_stream_write_timeout(void *instance, const uint8_t *data,
	size_t len, systime_t timeout);
static size_t usb_stream_read_timeout(void *instance, uint8_t *data,
	size_t len, systime_t timeout);

static const struct BaseChannelVMT usb_stream_vmt = {
	usb_stream_write,
	usb_stream_read,
	usb_stream_put,
	usb_stream_get,
	usb_stream_put_timeout,
	usb_stream_get_timeout,
	usb_stream_write_timeout,
	usb_stream_read_timeout
};

AT32SerialUSBDriver SDU1 = {
	&usb_stream_vmt
};

static otg_core_type usb_core_state;
static uint8_t usb_rx_packet[USBD_CDC_OUT_MAXPACKET_SIZE];
static uint8_t usb_tx_packet[USBD_CDC_IN_MAXPACKET_SIZE];
static uint16_t usb_rx_packet_pos;
static uint16_t usb_rx_packet_len;
static uint32_t previous_connection_state = USB_CONN_STATE_DEFAULT;
static bool usb_stream_initialized;

volatile uint32_t at32_usb_irq_count;
volatile uint32_t at32_usb_connection_state;
volatile uint32_t at32_usb_configured_count;
volatile uint32_t at32_usb_rx_bytes;
volatile uint32_t at32_usb_tx_bytes;
volatile uint32_t at32_usb_rx_packets;
volatile uint32_t at32_usb_tx_packets;
volatile uint32_t at32_usb_tx_busy_count;
volatile uint32_t at32_usb_stream_timeouts;
volatile uint32_t at32_usb_hardware_status;
volatile uint32_t at32_usb_init_ok;

static bool pin_is_usb_mux(uint32_t pin) {
	uint32_t mode = (GPIOA->cfgr >> (pin * 2U)) & 3U;
	uint32_t mux = (GPIOA->muxh >> ((pin - 8U) * 4U)) & 15U;

	return (mode == GPIO_MODE_MUX) && (mux == GPIO_MUX_10);
}

static void update_connection_state(void) {
	uint32_t state = (uint32_t)usbd_connect_state_get(&usb_core_state.dev);

	at32_usb_connection_state = state;
	if ((state == USB_CONN_STATE_CONFIGURED) &&
		(previous_connection_state != USB_CONN_STATE_CONFIGURED)) {
		at32_usb_configured_count++;
	}
	previous_connection_state = state;
}

static bool timeout_expired(systime_t start, systime_t timeout) {
	return (timeout != TIME_INFINITE) &&
		(chVTTimeElapsedSinceX(start) >= timeout);
}

static bool wait_one_tick(systime_t start, systime_t timeout) {
	if ((timeout == TIME_IMMEDIATE) || timeout_expired(start, timeout)) {
		return false;
	}
	chThdSleep(1U);
	return true;
}

static cdc_struct_type *cdc_state(void) {
	return (cdc_struct_type *)usb_core_state.dev.class_handler->pdata;
}

static size_t usb_stream_read_timeout(void *instance, uint8_t *data,
		size_t len, systime_t timeout) {
	systime_t start = chVTGetSystemTimeX();
	size_t read = 0U;

	(void)instance;
	if ((data == NULL) || (len == 0U) || !usb_stream_initialized) {
		return 0U;
	}

	while (read < len) {
		update_connection_state();

		if (usb_rx_packet_pos < usb_rx_packet_len) {
			data[read++] = usb_rx_packet[usb_rx_packet_pos++];
			continue;
		}

		usb_rx_packet_pos = 0U;
		usb_rx_packet_len = 0U;
		if (at32_usb_connection_state == USB_CONN_STATE_CONFIGURED) {
			usb_rx_packet_len = usb_vcp_get_rxdata(&usb_core_state.dev,
				usb_rx_packet);
			if (usb_rx_packet_len > 0U) {
				at32_usb_rx_bytes += usb_rx_packet_len;
				at32_usb_rx_packets++;
				continue;
			}
		}

		if (!wait_one_tick(start, timeout)) {
			break;
		}
	}

	return read;
}

static size_t usb_stream_write_timeout(void *instance, const uint8_t *data,
		size_t len, systime_t timeout) {
	systime_t start = chVTGetSystemTimeX();
	size_t written = 0U;
	cdc_struct_type *cdc;

	(void)instance;
	if ((data == NULL) || (len == 0U) || !usb_stream_initialized) {
		return 0U;
	}

	update_connection_state();
	if (at32_usb_connection_state != USB_CONN_STATE_CONFIGURED) {
		return 0U;
	}

	/*
	 * An immediate write cannot safely split a VESC frame: the middleware
	 * owns one 64-byte IN buffer until its completion IRQ. Drop the complete
	 * frame instead of placing a truncated frame on the wire.
	 */
	if ((timeout == TIME_IMMEDIATE) &&
		(len > USBD_CDC_IN_MAXPACKET_SIZE)) {
		at32_usb_stream_timeouts++;
		return 0U;
	}

	cdc = cdc_state();
	while (written < len) {
		size_t chunk = len - written;
		if (chunk > USBD_CDC_IN_MAXPACKET_SIZE) {
			chunk = USBD_CDC_IN_MAXPACKET_SIZE;
		}

		while (cdc->g_tx_completed == 0U) {
			at32_usb_tx_busy_count++;
			if (!wait_one_tick(start, timeout)) {
				at32_usb_stream_timeouts++;
				return written;
			}
		}

		memcpy(usb_tx_packet, data + written, chunk);
		if (usb_vcp_send_data(&usb_core_state.dev, usb_tx_packet,
				(uint16_t)chunk) != SUCCESS) {
			at32_usb_tx_busy_count++;
			if (!wait_one_tick(start, timeout)) {
				at32_usb_stream_timeouts++;
				return written;
			}
			continue;
		}

		written += chunk;
		at32_usb_tx_bytes += chunk;
		at32_usb_tx_packets++;

		/*
		 * For TIME_IMMEDIATE the single packet is now owned by USB. The next
		 * call observes g_tx_completed before touching usb_tx_packet.
		 */
		if (timeout == TIME_IMMEDIATE) {
			return written;
		}

		while (cdc->g_tx_completed == 0U) {
			if (!wait_one_tick(start, timeout)) {
				at32_usb_stream_timeouts++;
				return written;
			}
		}
	}

	return written;
}

static size_t usb_stream_write(void *instance, const uint8_t *data,
		size_t len) {
	return usb_stream_write_timeout(instance, data, len, TIME_INFINITE);
}

static size_t usb_stream_read(void *instance, uint8_t *data, size_t len) {
	return usb_stream_read_timeout(instance, data, len, TIME_INFINITE);
}

static msg_t usb_stream_put(void *instance, uint8_t byte) {
	return usb_stream_put_timeout(instance, byte, TIME_INFINITE);
}

static msg_t usb_stream_get(void *instance) {
	return usb_stream_get_timeout(instance, TIME_INFINITE);
}

static msg_t usb_stream_put_timeout(void *instance, uint8_t byte,
		systime_t timeout) {
	return usb_stream_write_timeout(instance, &byte, 1U, timeout) == 1U ?
		Q_OK : Q_TIMEOUT;
}

static msg_t usb_stream_get_timeout(void *instance, systime_t timeout) {
	uint8_t byte;
	return usb_stream_read_timeout(instance, &byte, 1U, timeout) == 1U ?
		(msg_t)byte : Q_TIMEOUT;
}

void comm_usb_serial_init(void) {
	const uint32_t required_interrupts = USB_OTG_RXFLVL_INT |
		USB_OTG_USBRST_INT | USB_OTG_ENUMDONE_INT |
		USB_OTG_IEPT_INT | USB_OTG_OEPT_INT;

	at32_usb_init_ok = 0U;
	at32_usb_hardware_status = 0U;
	usb_stream_initialized = false;
	usb_rx_packet_pos = 0U;
	usb_rx_packet_len = 0U;
	previous_connection_state = USB_CONN_STATE_DEFAULT;

	crm_usb_clock_source_select(CRM_USB_CLOCK_SOURCE_PLL);
	crm_usb_clock_div_set(CRM_USB_DIV_6);

	palSetPadMode(GPIOA, 11U, USB_PIN_MODE);
	palSetPadMode(GPIOA, 12U, USB_PIN_MODE);

	crm_periph_clock_enable(CRM_OTGFS1_PERIPH_CLOCK, TRUE);
	crm_periph_reset(CRM_OTGFS1_PERIPH_RESET, TRUE);
	crm_periph_reset(CRM_OTGFS1_PERIPH_RESET, FALSE);

	nvicDisableVector(OTGFS1_IRQn);
	if (usbd_init(&usb_core_state, USB_FULL_SPEED_CORE_ID, USB_ID,
			&cdc_class_handler, &cdc_desc_handler) != USB_OK) {
		return;
	}
	nvicEnableVector(OTGFS1_IRQn, AT32_USB_OTGFS1_IRQ_PRIORITY);
	usb_stream_initialized = true;
	at32_usb_init_ok = 1U;

	if ((CRM->misc1_bit.hick_to_usb == 0U) &&
		(CRM->misc2_bit.usbdiv == CRM_USB_DIV_6)) {
		at32_usb_hardware_status |= USB_STATUS_CLOCK_SOURCE;
	}
	if (CRM->ahben2_bit.otgfs1en != 0U) {
		at32_usb_hardware_status |= USB_STATUS_PERIPHERAL;
	}
	if (pin_is_usb_mux(11U) && pin_is_usb_mux(12U)) {
		at32_usb_hardware_status |= USB_STATUS_GPIO;
	}
	if ((usb_core_state.usb_reg == OTG1_GLOBAL) &&
		(usb_core_state.dev.usb_reg == OTG1_GLOBAL)) {
		at32_usb_hardware_status |= USB_STATUS_CORE;
	}
	if (OTG1_GLOBAL->gahbcfg_bit.glbintmsk != 0U) {
		at32_usb_hardware_status |= USB_STATUS_GLOBAL_IRQ;
	}
	if ((OTG1_GLOBAL->gintmsk & required_interrupts) ==
			required_interrupts) {
		at32_usb_hardware_status |= USB_STATUS_IRQ_MASK;
	}
	if (NVIC_GetEnableIRQ(OTGFS1_IRQn) != 0U) {
		at32_usb_hardware_status |= USB_STATUS_NVIC;
	}
	if (usb_stream_initialized) {
		at32_usb_hardware_status |= USB_STATUS_STREAM;
	}
}

void comm_usb_serial_stop(void) {
	if (usb_stream_initialized) {
		nvicDisableVector(OTGFS1_IRQn);
		usbd_disconnect(&usb_core_state.dev);
		OTG1_GLOBAL->gahbcfg_bit.glbintmsk = 0U;
		usb_stream_initialized = false;
	}

	crm_periph_reset(CRM_OTGFS1_PERIPH_RESET, TRUE);
	crm_periph_clock_enable(CRM_OTGFS1_PERIPH_CLOCK, FALSE);
	palSetPadMode(GPIOA, 11U, PAL_MODE_INPUT);
	palSetPadMode(GPIOA, 12U, PAL_MODE_INPUT);
}

int comm_usb_serial_is_active(void) {
	if (!usb_stream_initialized) {
		return 0;
	}
	update_connection_state();
	return at32_usb_connection_state == USB_CONN_STATE_CONFIGURED;
}

int comm_usb_serial_configured_cnt(void) {
	if (usb_stream_initialized) {
		update_connection_state();
	}
	return (int)at32_usb_configured_count;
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
