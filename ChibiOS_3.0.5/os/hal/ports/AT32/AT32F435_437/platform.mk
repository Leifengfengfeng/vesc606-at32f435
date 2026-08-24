# Minimal AT32F435/437 ChibiOS platform layer.
#
# PAL, periodic Cortex-M SysTick and the reviewed communication LLDs are included.
# Do not add STM32 LLD sources here: AT32 DMA, timers and other communication
# peripherals need native implementations.

PLATFORMSRC := $(CHIBIOS)/os/hal/ports/common/ARMCMx/nvic.c \
               $(CHIBIOS)/os/hal/ports/AT32/AT32F435_437/hal_lld.c \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/SYSTICKv1/st_lld.c \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/GPIOv1/pal_lld.c \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/CANv1/can_lld.c \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/I2Cv1/i2c_lld.c \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/SPIv1/spi_lld.c \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/TMRv1/icu_lld.c \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/USARTv1/serial_lld.c

PLATFORMINC := $(CHIBIOS)/os/hal/ports/common/ARMCMx \
               $(CHIBIOS)/os/hal/ports/AT32/AT32F435_437 \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/CANv1 \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/GPIOv1 \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/I2Cv1 \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/SPIv1 \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/TMRv1 \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/SYSTICKv1 \
               $(CHIBIOS)/os/hal/ports/AT32/LLD/USARTv1
