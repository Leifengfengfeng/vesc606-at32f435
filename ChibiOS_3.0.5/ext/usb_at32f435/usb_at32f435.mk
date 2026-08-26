# AT32F435 USB device middleware imported from Firmware Library V2.2.6.

AT32USB := $(CHIBIOS)/ext/usb_at32f435

AT32USBSRC := $(AT32USB)/usb_drivers/src/usb_core.c \
              $(AT32USB)/usb_drivers/src/usbd_core.c \
              $(AT32USB)/usb_drivers/src/usbd_int.c \
              $(AT32USB)/usb_drivers/src/usbd_sdr.c \
              $(AT32USB)/usbd_class/cdc/cdc_class.c \
              $(AT32USB)/usbd_class/cdc/cdc_desc.c

AT32USBINC := $(AT32USB)/usb_drivers/inc \
              $(AT32USB)/usbd_class/cdc
