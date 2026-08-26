PROJECT := vesc_bootloader_at32f435
BUILD_DIR := build/at32f435

TOOLCHAIN_PREFIX ?= arm-none-eabi-
CC := $(TOOLCHAIN_PREFIX)gcc
CP := $(TOOLCHAIN_PREFIX)objcopy
SZ := $(TOOLCHAIN_PREFIX)size

CPU_FLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS := -DAT32F435RGT7 -DUSE_STDPERIPH_DRIVER -DHEXT_VALUE=8000000U \
        -DVECT_TAB_OFFSET=0x000E0000U
INCLUDES := -I. -Iheatshrink -Iat32/cmsis -Iat32/drivers/inc

CFLAGS := $(CPU_FLAGS) $(DEFS) $(INCLUDES) \
          -O2 -g3 -std=gnu99 -Wall -Wextra -Werror=implicit-function-declaration \
          -ffunction-sections -fdata-sections -fno-common \
          -MMD -MP
ASFLAGS := $(CPU_FLAGS) $(DEFS) $(INCLUDES) -x assembler-with-cpp
LDFLAGS := $(CPU_FLAGS) -Tld_bootloader.ld -nostartfiles \
           -Wl,--gc-sections -Wl,-Map,$(BUILD_DIR)/$(PROJECT).map \
           -Wl,--print-memory-usage --specs=nano.specs --specs=nosys.specs

CSRC := main.c \
        crc.c \
        buffer.c \
        heatshrink/heatshrink_decoder.c \
        at32/cmsis/system_at32f435_437.c \
        at32/drivers/src/at32f435_437_crm.c \
        at32/drivers/src/at32f435_437_gpio.c \
        at32/drivers/src/at32f435_437_flash.c \
        at32/drivers/src/at32f435_437_wdt.c

ASRC := at32/cmsis/startup_at32f435_437.s

COBJ := $(addprefix $(BUILD_DIR)/,$(CSRC:.c=.o))
AOBJ := $(addprefix $(BUILD_DIR)/,$(ASRC:.s=.o))
OBJ := $(COBJ) $(AOBJ)
DEP := $(COBJ:.o=.d)

.PHONY: all clean size

all: $(BUILD_DIR)/$(PROJECT).elf \
     $(BUILD_DIR)/$(PROJECT).bin \
     $(BUILD_DIR)/$(PROJECT).hex

$(BUILD_DIR)/$(PROJECT).elf: $(OBJ) ld_bootloader.ld
	@mkdir -p $(dir $@)
	$(CC) $(OBJ) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/$(PROJECT).bin: $(BUILD_DIR)/$(PROJECT).elf
	$(CP) -O binary $< $@

$(BUILD_DIR)/$(PROJECT).hex: $(BUILD_DIR)/$(PROJECT).elf
	$(CP) -O ihex $< $@

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	$(CC) $(ASFLAGS) -c $< -o $@

size: $(BUILD_DIR)/$(PROJECT).elf
	$(SZ) $<

clean:
	rm -rf $(BUILD_DIR)

-include $(DEP)
