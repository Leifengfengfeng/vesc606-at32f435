/* AT32F435 OTGFS1 device configuration for the VESC CDC foundation. */

#ifndef VESC_AT32_USB_CONF_H_
#define VESC_AT32_USB_CONF_H_

#include <stddef.h>

#include "at32f435_437_conf.h"

#define USE_OTG_DEVICE_MODE

#define USB_ID                           USB_OTG1_ID
#define USBD_SUPPORT_WINUSB              0

/* FIFO sizes are 32-bit words and remain below the 320-word OTGFS FIFO. */
#define USBD_RX_SIZE                     128U
#define USBD_EP0_TX_SIZE                 24U
#define USBD_EP1_TX_SIZE                 20U
#define USBD_EP2_TX_SIZE                 20U
#define USBD_EP3_TX_SIZE                 20U
#define USBD_EP4_TX_SIZE                 20U
#define USBD_EP5_TX_SIZE                 20U
#define USBD_EP6_TX_SIZE                 20U
#define USBD_EP7_TX_SIZE                 20U

/* The vendor core compiles its OTGFS2 allocation block for this device too. */
#define USBD2_RX_SIZE                    128U
#define USBD2_EP0_TX_SIZE                24U
#define USBD2_EP1_TX_SIZE                20U
#define USBD2_EP2_TX_SIZE                20U
#define USBD2_EP3_TX_SIZE                20U
#define USBD2_EP4_TX_SIZE                20U
#define USBD2_EP5_TX_SIZE                20U
#define USBD2_EP6_TX_SIZE                20U
#define USBD2_EP7_TX_SIZE                20U

/* The 72_240DHP connection does not route VBUS sense to PA9. */
#define USB_VBUS_IGNORE

/* V2.2.6 device middleware has intentionally unused callback parameters. */
#if defined(__GNUC__)
#pragma GCC diagnostic ignored "-Wunused-parameter"
#endif

void usb_delay_ms(uint32_t ms);
void usb_delay_us(uint32_t us);

#endif /* VESC_AT32_USB_CONF_H_ */
