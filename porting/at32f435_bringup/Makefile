##############################################################################
# Standalone AT32F435 + ChibiOS bring-up image.
#
# This is a direct-SWD validation target, not the VESC motor-control firmware.
##############################################################################

ROOT := ../..
CHIBIOS := $(ROOT)/ChibiOS_3.0.5

PROJECT := at32f435_bringup
BUILDDIR := $(ROOT)/build/at32f435_bringup

AT32_DEVICE ?= AT32F435RGT7
AT32_HEXT_VALUE ?= 8000000

TCHAIN_PREFIX ?= $(ROOT)/tools/gcc-arm-none-eabi-7-2018-q2-update/bin/arm-none-eabi-

USE_OPT = -O2 -ggdb -fomit-frame-pointer -falign-functions=16 -std=gnu99 \
          -ffunction-sections -fdata-sections -fsingle-precision-constant \
          -specs=nosys.specs
USE_COPT =
USE_CPPOPT = -fno-rtti
USE_LINK_GC = yes
USE_LDOPT = --print-memory-usage
USE_LTO = no
USE_THUMB = yes
USE_VERBOSE_COMPILE = no
USE_SMART_BUILD = no
USE_PROCESS_STACKSIZE = 0x400
USE_EXCEPTIONS_STACKSIZE = 0x400
USE_FPU = hard

include $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC/mk/startup_at32f435_437.mk
include $(CHIBIOS)/os/hal/hal.mk
include $(CHIBIOS)/os/hal/ports/AT32/AT32F435_437/platform.mk
include $(CHIBIOS)/os/hal/osal/rt/osal.mk
include $(CHIBIOS)/os/rt/rt.mk
include $(CHIBIOS)/os/rt/ports/ARMCMx/compilers/GCC/mk/port_v7m.mk
include $(CHIBIOS)/ext/stdperiph_at32f435/at32lib.mk

LDSCRIPT = $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC/ld/AT32F435xG_bringup.ld

CSRC = $(STARTUPSRC) \
       $(KERNSRC) \
       $(PORTSRC) \
       $(OSALSRC) \
       $(HALSRC) \
       $(PLATFORMSRC) \
       $(AT32SRC) \
       board.c \
       main.c

CPPSRC =
ACSRC =
ACPPSRC =
TCSRC =
TCPPSRC =
ASMSRC = $(STARTUPASM) $(PORTASM) $(OSALASM)

INCDIR = $(STARTUPINC) $(KERNINC) $(PORTINC) $(OSALINC) \
         $(HALINC) $(PLATFORMINC) $(AT32INC)

MCU = cortex-m4
TRGT = $(TCHAIN_PREFIX)
CC = $(TRGT)gcc
CPPC = $(TRGT)g++
LD = $(TRGT)gcc
CP = $(TRGT)objcopy
AS = $(TRGT)gcc -x assembler-with-cpp
AR = $(TRGT)ar
OD = $(TRGT)objdump
SZ = $(TRGT)size
HEX = $(CP) -O ihex
BIN = $(CP) -O binary

AOPT =
TOPT = -mthumb -DTHUMB
CWARN = -Wall -Wextra -Wundef -Wstrict-prototypes -Wshadow
CPPWARN = -Wall -Wextra -Wundef

UDEFS = -D$(AT32_DEVICE) -DUSE_STDPERIPH_DRIVER \
        -DHEXT_VALUE=$(AT32_HEXT_VALUE)U -DAT32_BRINGUP_IMAGE=1
UADEFS = -D$(AT32_DEVICE)
UINCDIR =
ULIBDIR =
ULIBS = -lm

RULESPATH = $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC
include $(RULESPATH)/rules.mk

# ChibiOS 3 rules create these directories in parallel but do not express the
# parent dependency. Make it explicit so clean parallel builds are reliable.
$(OBJDIR) $(LSTDIR): | $(BUILDDIR)
