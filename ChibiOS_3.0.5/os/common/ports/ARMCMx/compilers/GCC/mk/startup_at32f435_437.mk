# ChibiOS generic Cortex-M4 startup plus Artery AT32F435/437 CMSIS system file.
#
# Do not also link startup_at32f435_437.s from the vendor BSP: ChibiOS supplies
# Reset_Handler and the vector table through crt0_v7m.s and vectors.c.

AT32CMSIS = $(CHIBIOS)/os/ext/CMSIS/AT32/AT32F435_437

STARTUPSRC = $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC/crt1.c \
             $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC/vectors.c \
             $(AT32CMSIS)/device_support/system_at32f435_437.c

STARTUPASM = $(CHIBIOS)/os/common/ports/ARMCMx/compilers/GCC/crt0_v7m.s

STARTUPINC = $(CHIBIOS)/os/common/ports/ARMCMx/devices/AT32F435_437 \
             $(AT32CMSIS)/core_support \
             $(AT32CMSIS)/device_support

# Reference-only vendor linker scripts live here. The VESC build must use a
# separately reviewed linker script that preserves its bootloader/CRC layout.
STARTUPLD = $(AT32CMSIS)/device_support/linker

