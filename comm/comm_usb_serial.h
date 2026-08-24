/*
	AT32F435 implementation of the existing VESC USB serial transport.

	The public VESC API is intentionally unchanged. SDU1 keeps the stream
	interface expected by comm_usb.c, while its methods are backed by the
	Artery OTGFS1 CDC middleware.
*/

#ifndef COMM_USB_SERIAL_H_
#define COMM_USB_SERIAL_H_

#include "hal.h"

#define COMM_USB_SERIAL_STATUS_EXPECTED 0xFFU

typedef struct {
	const struct BaseChannelVMT *vmt;
} AT32SerialUSBDriver;

/* Existing stream object consumed by comm_usb.c. */
extern AT32SerialUSBDriver SDU1;

/* Debugger probes for the native AT32 transport. */
extern volatile uint32_t at32_usb_irq_count;
extern volatile uint32_t at32_usb_connection_state;
extern volatile uint32_t at32_usb_configured_count;
extern volatile uint32_t at32_usb_rx_bytes;
extern volatile uint32_t at32_usb_tx_bytes;
extern volatile uint32_t at32_usb_rx_packets;
extern volatile uint32_t at32_usb_tx_packets;
extern volatile uint32_t at32_usb_tx_busy_count;
extern volatile uint32_t at32_usb_stream_timeouts;
extern volatile uint32_t at32_usb_hardware_status;
extern volatile uint32_t at32_usb_init_ok;

/* Existing VESC functions. */
void comm_usb_serial_init(void);
void comm_usb_serial_stop(void);
int comm_usb_serial_is_active(void);
int comm_usb_serial_configured_cnt(void);

#endif /* COMM_USB_SERIAL_H_ */
