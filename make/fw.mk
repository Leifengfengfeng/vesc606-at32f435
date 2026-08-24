##############################################################################
# Build global options
# NOTE: Can be overridden externally.
#

# This makefile has one immutable target: AT32F435RGT7 on 72_240DHP.
# Unported STM32-era sources can remain as references but are not selectable.

USE_LISPBM ?= 1

# Compiler options here.
ifeq ($(USE_OPT),)
  USE_OPT = -O2 -ggdb -fomit-frame-pointer -falign-functions=16 -std=gnu99 -D_GNU_SOURCE
  USE_OPT += $(build_args)
  USE_OPT += -DLBM_USE_DYN_FUNS -DLBM_USE_DYN_MACROS -DLBM_USE_DYN_LOOPS -DLBM_USE_TIME_QUOTA
  USE_OPT += -DLBM_USE_ERROR_LINENO -DLBM_USE_MACRO_REST_ARGS
  USE_OPT += -fsingle-precision-constant -Wdouble-promotion -specs=nosys.specs
endif

# C specific options here (added to USE_OPT).
ifeq ($(USE_COPT),)
  USE_COPT =
endif

# C++ specific options here (added to USE_OPT).
ifeq ($(USE_CPPOPT),)
  USE_CPPOPT = -fno-rtti
endif

# Enable this if you want the linker to remove unused code and data
ifeq ($(USE_LINK_GC),)
  USE_LINK_GC = yes
endif

# Linker extra options here.
ifeq ($(USE_LDOPT),)
  USE_LDOPT = --print-memory-usage
endif

# Enable this if you want link time optimizations (LTO)
ifeq ($(USE_LTO),)
  USE_LTO = no
endif

# If enabled, this option allows to compile the application in THUMB mode.
ifeq ($(USE_THUMB),)
  USE_THUMB = yes
endif

# Enable this if you want to see the full log while compiling.
ifeq ($(USE_VERBOSE_COMPILE),)
  USE_VERBOSE_COMPILE = no
endif

# If enabled, this option makes the build process faster by not compiling
# modules not used in the current configuration.
ifeq ($(USE_SMART_BUILD),)
  USE_SMART_BUILD = yes
endif

#
# Build global options
##############################################################################

##############################################################################
# Architecture or project specific options
#

# Stack size to be allocated to the Cortex-M process stack. This stack is
# the stack used by the main() thread.
ifeq ($(USE_PROCESS_STACKSIZE),)
  USE_PROCESS_STACKSIZE = 0x800
endif

# Stack size to the allocated to the Cortex-M main/exceptions stack. This
# stack is used for processing interrupts and exceptions.
ifeq ($(USE_EXCEPTIONS_STACKSIZE),)
  USE_EXCEPTIONS_STACKSIZE = 0x800
endif

# Enables the use of FPU on Cortex-M4 (no, softfp, hard).
ifeq ($(USE_FPU),)
  USE_FPU = hard
endif

#
# Architecture or project specific options
##############################################################################

##############################################################################
# Project, sources and paths
#

# Imported source files and paths
CHIBIOS = ChibiOS_3.0.5
# The upstream halconf.h is preserved verbatim. ChibiOS smart-build reads the
# effective AT32 frontend selection from mcuconf.h instead of parsing upstream
# defaults that are overridden there.
HALCONF_FILE = mcuconf.h
# Startup files
include $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC/mk/startup_at32f435_437.mk
# HAL-OSAL files
include $(CHIBIOS)/os/hal/hal.mk
include $(CHIBIOS)/os/hal/ports/AT32/AT32F435_437/platform.mk
include $(CHIBIOS)/os/hal/osal/rt/osal.mk
# RTOS files
include $(CHIBIOS)/os/rt/rt.mk
include $(CHIBIOS)/os/rt/ports/ARMCMx/compilers/GCC/mk/port_v7m.mk
# Vendor library declarations. The native VESC drivers now use the complete
# AT32 peripheral library (I2C/SPI/SCFG/EXINT included), so compile the full
# vendor source list rather than the early bring-up whitelist.
include $(CHIBIOS)/ext/stdperiph_at32f435/at32lib.mk
include applications/applications.mk
include libcanard/canard.mk
include encoder/encoder.mk
include imu/imu.mk

ifeq ($(USE_LISPBM),1)
  include lispBM/lispbm.mk
  USE_OPT += -DUSE_LISPBM
endif

# AT32F435 USB device middleware supplied by Firmware Library V2.2.6.
AT32FWLIB = AT32F435_437_Firmware_Library_V2.2.6
AT32USBD = $(AT32FWLIB)/middlewares/usb_drivers
AT32CDC = $(AT32FWLIB)/middlewares/usbd_class/cdc
AT32USBDEVSRC = $(AT32USBD)/src/usb_core.c \
                $(AT32USBD)/src/usbd_core.c \
                $(AT32USBD)/src/usbd_int.c \
                $(AT32USBD)/src/usbd_sdr.c \
                $(AT32CDC)/cdc_class.c \
                $(AT32CDC)/cdc_desc.c

# Define linker script file here
LDSCRIPT = $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC/ld/AT32F435xG.ld

# C sources that can be compiled in ARM or THUMB mode depending on the global
# setting.
CSRC = $(STARTUPSRC) \
       $(KERNSRC) \
       $(PORTSRC) \
       $(OSALSRC) \
       $(HALSRC) \
       $(PLATFORMSRC) \
       $(AT32SRC) \
       $(AT32USBDEVSRC) \
       main.c \
       flash_helper.c \
       conf_general.c \
       events.c \
       timeout.c \
       terminal.c \
       bms.c \
       confgenerator.c \
       conf_custom.c \
       util/lzo/minilzo.c \
       $(APPSRC) \
       $(CANARDSRC) \
       hwconf/shutdown.c \
       driver/timer.c \
       driver/eeprom.c \
       driver/i2c_bb.c \
       driver/ledpwm.c \
       driver/servo_dec.c \
       driver/spi_bb.c \
       driver/pwm_servo.c \
       driver/lora/SX1278.c \
       driver/lora/lora.c \
       driver/lora/SX1278_hw.c \
       driver/nrf/spi_sw.c \
       driver/nrf/rf.c \
       driver/nrf/rfhelp.c \
       driver/nrf/nrf_driver.c \
       $(IMUSRC) \
       motor/foc_math.c \
       motor/mc_interface.c \
       motor/mcpwm.c \
       motor/mcpwm_foc.c \
       motor/virtual_motor.c \
       $(ENCSRC) \
       hwconf/hw.c \
       hwconf/72_240DHP/board_at32f435.c \
       comm/comm_usb_serial.c \
       comm/comm_usb.c \
       comm/comm_can.c \
       comm/commands.c \
       comm/log.c \
       comm/packet.c \
       util/buffer.c \
       util/digital_filter.c \
       util/mempools.c \
       util/crc.c \
       util/utils_math.c \
       util/utils_sys.c \
       util/worker.c

ifeq ($(USE_LISPBM),1)
  CSRC += $(LISPBMSRC)
endif

# C++ sources that can be compiled in ARM or THUMB mode depending on the global
# setting.
CPPSRC =

# C sources to be compiled in ARM mode regardless of the global setting.
# NOTE: Mixing ARM and THUMB mode enables the -mthumb-interwork compiler
#       option that results in lower performance and larger code size.
ACSRC =

# C++ sources to be compiled in ARM mode regardless of the global setting.
# NOTE: Mixing ARM and THUMB mode enables the -mthumb-interwork compiler
#       option that results in lower performance and larger code size.
ACPPSRC =

# C sources to be compiled in THUMB mode regardless of the global setting.
# NOTE: Mixing ARM and THUMB mode enables the -mthumb-interwork compiler
#       option that results in lower performance and larger code size.
TCSRC =

# C sources to be compiled in THUMB mode regardless of the global setting.
# NOTE: Mixing ARM and THUMB mode enables the -mthumb-interwork compiler
#       option that results in lower performance and larger code size.
TCPPSRC =

# List ASM source files here
ASMSRC = $(STARTUPASM) $(PORTASM) $(OSALASM)

INCDIR = . hwconf/72_240DHP hwconf \
         $(STARTUPINC) $(KERNINC) $(PORTINC) $(OSALINC) \
         $(HALINC) $(PLATFORMINC) $(AT32INC) \
         $(AT32USBD)/inc $(AT32CDC) \
         applications comm comm/at32_usb driver driver/lora driver/nrf encoder \
         $(CANARDINC) $(IMUINC) motor util \
         util/lzo qmlui blackmagic

ifeq ($(USE_LISPBM),1)
  INCDIR += $(LISPBMINC)
endif

#
# Project, sources and paths
##############################################################################

##############################################################################
# Compiler settings
#

MCU  = cortex-m4

TRGT = $(TCHAIN_PREFIX)
CC   = $(TRGT)gcc
CPPC = $(TRGT)g++
# Enable loading with g++ only if you need C++ runtime support.
# NOTE: You can use C++ even without C++ support if you are careful. C++
#       runtime support makes code size explode.
LD   = $(TRGT)gcc
#LD   = $(TRGT)g++
CP   = $(TRGT)objcopy
AS   = $(TRGT)gcc -x assembler-with-cpp
AR   = $(TRGT)ar
OD   = $(TRGT)objdump
SZ   = $(TRGT)size
HEX  = $(CP) -O ihex
BIN  = $(CP) -O binary

# ARM-specific options here
AOPT =

# THUMB-specific options here
TOPT = -mthumb -DTHUMB

# Define C warning options here
CWARN = -Wall -Wextra -Wundef -Wstrict-prototypes -Wshadow

# Define C++ warning options here
CPPWARN = -Wall -Wextra -Wundef

#
# Compiler settings
##############################################################################

##############################################################################
# Start of user section
#

# List all user C define here, like -D_DEBUG=1
UDEFS = -DAT32F435RGT7 -DHEXT_VALUE=8000000U \
        -DUSE_STDPERIPH_DRIVER \
        -DHW_SOURCE=\"hwconf/72_240DHP/hw_72_240DHP.c\" \
        -DHW_HEADER=\"hw_72_240DHP.h\" \
        -DGIT_COMMIT_HASH=\"at32f435-port\"

# Define ASM defines here
UADEFS = -DAT32F435RGT7

# List all user directories here
UINCDIR =

# List the user directory to look for the libraries here
ULIBDIR =

# List all user libraries here
ULIBS = -lm

#
# End of user defines
##############################################################################

RULESPATH = $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC
include $(RULESPATH)/rules.mk

build/$(PROJECT)/$(PROJECT).bin: build/$(PROJECT)/$(PROJECT).elf
	$(BIN) build/$(PROJECT)/$(PROJECT).elf build/$(PROJECT)/$(PROJECT).bin --gap-fill 0xFF
