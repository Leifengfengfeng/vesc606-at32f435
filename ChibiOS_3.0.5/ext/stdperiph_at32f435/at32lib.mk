# AT32F435/437 standard peripheral library V2.2.6.
#
# Keep this file separate from stdperiph_stm32f4/stm32lib.mk.  The main
# firmware build will select exactly one vendor library once the AT32 HAL/LLD
# port is ready.

AT32SRC = $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_acc.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_adc.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_can.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_crc.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_crm.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_dac.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_debug.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_dma.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_dvp.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_edma.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_emac.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_ertc.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_exint.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_flash.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_gpio.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_i2c.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_misc.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_pwc.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_qspi.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_scfg.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_sdio.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_spi.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_tmr.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_usart.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_usb.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_wdt.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_wwdt.c \
          $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_xmc.c

AT32INC = $(CHIBIOS)/ext/stdperiph_at32f435/inc

# Minimal vendor sources required by the native VESC core profile. Keeping
# this list separate ensures that disabled peripherals are not merely left
# uninitialized; their vendor implementations are not compiled at all.
AT32CORESRC = $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_adc.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_crm.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_can.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_debug.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_dma.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_flash.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_pwc.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_tmr.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_usart.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_usb.c \
              $(CHIBIOS)/ext/stdperiph_at32f435/src/at32f435_437_wdt.c
