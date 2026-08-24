##############################################################################
# AT32F435 bootstrap compile check
#
# This target intentionally compiles objects only. It validates the imported
# CMSIS files, the ChibiOS generic Cortex-M startup and the Artery V2.2.6
# StdPeriph library without pretending that the AT32 ChibiOS HAL/LLD port is
# complete or producing flashable motor-control firmware.
##############################################################################

CHIBIOS ?= ChibiOS_3.0.5
BUILDDIR ?= build/at32f435_bootstrap
AT32_DEVICE ?= AT32F435RGT7
AT32_HEXT_VALUE ?= 8000000

# Repository-local toolchain avoids the unquoted Program Files path selected
# by the legacy Windows tool discovery in the main firmware build.
TCHAIN_PREFIX ?= $(CURDIR)/tools/gcc-arm-none-eabi-7-2018-q2-update/bin/arm-none-eabi-

CC = $(TCHAIN_PREFIX)gcc
AS = $(TCHAIN_PREFIX)gcc -x assembler-with-cpp

include $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC/mk/startup_at32f435_437.mk
include $(CHIBIOS)/ext/stdperiph_at32f435/at32lib.mk

CSRC = $(STARTUPSRC) $(AT32SRC)
ASMSRC = $(STARTUPASM)

INCDIR = $(STARTUPINC) $(AT32INC)
INCLUDES = $(addprefix -I,$(INCDIR))

MCFLAGS = -mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16
CFLAGS = $(MCFLAGS) -std=gnu99 -O0 -g3 -ffunction-sections -fdata-sections \
         -Wall -Wextra -Wundef -D$(AT32_DEVICE) -DUSE_STDPERIPH_DRIVER \
         -DHEXT_VALUE=$(AT32_HEXT_VALUE)U
ASFLAGS = $(MCFLAGS) -D$(AT32_DEVICE) -D_FROM_ASM_

COBJS = $(addprefix $(BUILDDIR)/,$(notdir $(CSRC:.c=.o)))
AOBJS = $(addprefix $(BUILDDIR)/,$(notdir $(ASMSRC:.s=.o)))
OBJS = $(COBJS) $(AOBJS)

vpath %.c $(sort $(dir $(CSRC)))
vpath %.s $(sort $(dir $(ASMSRC)))

.DEFAULT_GOAL := all
.PHONY: all
all: $(OBJS)
	@echo "AT32 bootstrap compile check passed: $(AT32_DEVICE)"
	@echo "Objects only; no flashable firmware was linked."

$(BUILDDIR):
	mkdir -p "$@"

$(BUILDDIR)/%.o: %.c | $(BUILDDIR)
	$(CC) $(CFLAGS) $(INCLUDES) -MMD -MP -c "$<" -o "$@"

$(BUILDDIR)/%.o: %.s | $(BUILDDIR)
	$(AS) $(ASFLAGS) $(INCLUDES) -c "$<" -o "$@"

-include $(COBJS:.o=.d)

