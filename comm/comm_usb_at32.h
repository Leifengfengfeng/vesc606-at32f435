/* AT32F435 OTGFS1 CDC transport foundation. */

#ifndef COMM_USB_AT32_H_
#define COMM_USB_AT32_H_

#include <stdbool.h>
#include <stdint.h>

#define COMM_USB_AT32_STATUS_EXPECTED     0xFFU

extern volatile uint32_t at32_usb_irq_count;
extern volatile uint32_t at32_usb_connection_state;
extern volatile uint32_t at32_usb_configured_count;
extern volatile uint32_t at32_usb_rx_bytes;
extern volatile uint32_t at32_usb_tx_bytes;
extern volatile uint32_t at32_usb_echo_frames;
extern volatile uint32_t at32_usb_tx_busy_count;

bool comm_usb_at32_init(void);
uint32_t comm_usb_at32_hardware_status(void);
void comm_usb_at32_disconnect(void);

#endif /* COMM_USB_AT32_H_ */
