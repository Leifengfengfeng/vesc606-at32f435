# Makefile for Rootloader project
.DEFAULT_GOAL := help

WHEREAMI := $(dir $(lastword $(MAKEFILE_LIST)))
ROOT_DIR := $(realpath $(WHEREAMI)/ )

# configure some directories that are relative to wherever ROOT_DIR is located
TOOLS_DIR := $(ROOT_DIR)/tools
MAKE_DIR := $(ROOT_DIR)/make
BUILD_DIR := $(ROOT_DIR)/build
DL_DIR    := $(ROOT_DIR)/downloads
BOOTLOADER_DIR := $(ROOT_DIR)/bootloader_at32
BOOTLOADER_BUILD_DIR := $(BOOTLOADER_DIR)/build/at32f435
COMBINED_DEBUG_DIR := $(BUILD_DIR)/combined_debug
COMBINED_DEBUG_ELF := $(COMBINED_DEBUG_DIR)/72_240DHP_app_bootloader.elf
COMBINED_DEBUG_HEX := $(COMBINED_DEBUG_DIR)/72_240DHP_app_bootloader.hex
COMBINED_DEBUG_BIN := $(COMBINED_DEBUG_DIR)/72_240DHP_app_bootloader.bin
COMBINED_APP_OBJ := $(COMBINED_DEBUG_DIR)/app_image.o
COMBINED_BOOTLOADER_OBJ := $(COMBINED_DEBUG_DIR)/bootloader_image.o

# import macros common to all supported build systems
include $(ROOT_DIR)/make/system-id.mk

# import macros that are OS specific
include $(ROOT_DIR)/make/$(OSFAMILY).mk

# include the tools makefile
include $(ROOT_DIR)/make/tools.mk

# Clean out undesirable variables from the environment and command-line
# to remove the chance that they will cause problems with our build
define SANITIZE_VAR
$(if $(filter-out undefined,$(origin $(1))),
  $(info *NOTE*      Sanitized $(2) variable '$(1)' from $(origin $(1)))
  MAKEOVERRIDES = $(filter-out $(1)=%,$(MAKEOVERRIDES))
  override $(1) :=
  unexport $(1)
)
endef

# These specific variables can influence gcc in unexpected (and undesirable) ways
SANITIZE_GCC_VARS := TMPDIR GCC_EXEC_PREFIX COMPILER_PATH LIBRARY_PATH
SANITIZE_GCC_VARS += CFLAGS CPATH C_INCLUDE_PATH CPLUS_INCLUDE_PATH OBJC_INCLUDE_PATH DEPENDENCIES_OUTPUT
SANITIZE_GCC_VARS += ARCHFLAGS
$(foreach var, $(SANITIZE_GCC_VARS), $(eval $(call SANITIZE_VAR,$(var),disallowed)))

# These specific variables used to be valid but now they make no sense
SANITIZE_DEPRECATED_VARS := FOO_BAR
$(foreach var, $(SANITIZE_DEPRECATED_VARS), $(eval $(call SANITIZE_VAR,$(var),deprecated)))

# Decide on a verbosity level based on the V= parameter
export AT := @

ifndef V
export V0    :=
export V1    := $(AT)
else ifeq ($(V), 0)
export V0    := $(AT)
export V1    := $(AT)
else ifeq ($(V), 1)
endif


##############################
#
# Help instructions
#
##############################
.PHONY: help
help:
	@echo ""
	@echo "   This Makefile is known to work on Linux and Mac in a standard shell environment."
	@echo ""
	@echo "   Here is a summary of the available targets:"
	@echo ""
	@echo "   [Tool Installers]"
	@echo "     arm_sdk_install      - Install the GNU ARM gcc toolchain"
	@echo "     qt_install           - Install the all tools for Qt"
	@echo ""
	@echo "   [Unit Tests]"
	@echo "     all_ut               - Build all unit tests"
	@echo "     all_ut_xml           - Run all unit tests and capture all XML output to files"
	@echo "     all_ut_run           - Run all unit tests and dump XML output to console"
	@echo ""
	@echo "   [Firmware]"
	@echo "     fw / 72_240DHP        - Build the default 72_240DHP board"
	@echo "     GK72260               - Build the GK72260 board"
	@echo "     hw_40_6               - Build the hw_40_6 board"
	@echo "     all_fw                - Build all three AT32 boards"
	@echo "     fw_clean              - Remove the default board output"
	@echo "     combined_debug        - Build APP + tail bootloader debug image"
	@echo ""
	@echo "   Hint: Add V=1 to your command line to see verbose build output."
	@echo ""
	@echo "   Note: All tools will be installed into $(TOOLS_DIR)"
	@echo "         All build output will be placed in $(BUILD_DIR)"
	@echo ""


$(DL_DIR):
	$(V1) $(MKDIR) $@

$(TOOLS_DIR):
	$(V1) $(MKDIR) $@

.PHONY: fw fw_clean 72_240DHP GK72260 hw_40_6
.PHONY: fw_72_240DHP fw_GK72260 fw_hw_40_6
.PHONY: fw_72_240DHP_clean fw_GK72260_clean fw_hw_40_6_clean

fw: fw_72_240DHP
fw_clean: fw_72_240DHP_clean
72_240DHP: fw_72_240DHP
GK72260: fw_GK72260
hw_40_6: fw_hw_40_6

fw_72_240DHP:
	$(V1) "$(MAKE)" -f $(MAKE_DIR)/fw.mk \
		TCHAIN_PREFIX="$(ARM_SDK_PREFIX)" \
		BUILDDIR="$(BUILD_DIR)/72_240DHP" \
		PROJECT="72_240DHP" \
		HW_DIR="hwconf/72_240DHP" \
		HW_SRC="hwconf/72_240DHP/hw_72_240DHP.c" \
		HW_HEADER="hw_72_240DHP.h" \
		USE_VERBOSE_COMPILE=no

fw_72_240DHP_clean:
	$(V1) "$(MAKE)" -f $(MAKE_DIR)/fw.mk \
		TCHAIN_PREFIX="$(ARM_SDK_PREFIX)" \
		BUILDDIR="$(BUILD_DIR)/72_240DHP" \
		PROJECT="72_240DHP" \
		HW_DIR="hwconf/72_240DHP" \
		HW_SRC="hwconf/72_240DHP/hw_72_240DHP.c" \
		HW_HEADER="hw_72_240DHP.h" \
		clean

fw_GK72260:
	$(V1) "$(MAKE)" -f $(MAKE_DIR)/fw.mk \
		TCHAIN_PREFIX="$(ARM_SDK_PREFIX)" \
		BUILDDIR="$(BUILD_DIR)/GK72260" \
		PROJECT="GK72260" \
		HW_DIR="hwconf/GK72260" \
		HW_SRC="hwconf/GK72260/hw_GK72260.c" \
		HW_HEADER="hw_GK72260.h" \
		USE_VERBOSE_COMPILE=no

fw_GK72260_clean:
	$(V1) "$(MAKE)" -f $(MAKE_DIR)/fw.mk \
		TCHAIN_PREFIX="$(ARM_SDK_PREFIX)" \
		BUILDDIR="$(BUILD_DIR)/GK72260" \
		PROJECT="GK72260" \
		HW_DIR="hwconf/GK72260" \
		HW_SRC="hwconf/GK72260/hw_GK72260.c" \
		HW_HEADER="hw_GK72260.h" \
		clean

fw_hw_40_6:
	$(V1) "$(MAKE)" -f $(MAKE_DIR)/fw.mk \
		TCHAIN_PREFIX="$(ARM_SDK_PREFIX)" \
		BUILDDIR="$(BUILD_DIR)/hw_40_6" \
		PROJECT="hw_40_6" \
		HW_DIR="hwconf/hw_40_6" \
		HW_SRC="hwconf/hw_40_6/hw_40_6FET.c" \
		HW_HEADER="hw_40_6FET.h" \
		USE_VERBOSE_COMPILE=no

fw_hw_40_6_clean:
	$(V1) "$(MAKE)" -f $(MAKE_DIR)/fw.mk \
		TCHAIN_PREFIX="$(ARM_SDK_PREFIX)" \
		BUILDDIR="$(BUILD_DIR)/hw_40_6" \
		PROJECT="hw_40_6" \
		HW_DIR="hwconf/hw_40_6" \
		HW_SRC="hwconf/hw_40_6/hw_40_6FET.c" \
		HW_HEADER="hw_40_6FET.h" \
		clean

##############################
#
# Build and Upload
#
##############################

.PHONY: size
size: fw
	@"$(ARM_SDK_PREFIX)size" "$(BUILD_DIR)/72_240DHP/72_240DHP.elf"

.PHONY: bootloader_at32 combined_debug
bootloader_at32:
	$(V1) "$(MAKE)" -C "$(BOOTLOADER_DIR)" \
		TOOLCHAIN_PREFIX="$(ARM_SDK_PREFIX)" -j4

combined_debug: fw_72_240DHP bootloader_at32
	$(V1) $(MKDIR) "$(COMBINED_DEBUG_DIR)"
	$(V1) "$(ARM_SDK_PREFIX)objcopy" -I binary -O elf32-littlearm -B arm \
		--rename-section .data=.app_image,alloc,load,readonly,code,contents \
		"$(BUILD_DIR)/72_240DHP/72_240DHP.bin" \
		"$(COMBINED_APP_OBJ)"
	$(V1) "$(ARM_SDK_PREFIX)objcopy" -I binary -O elf32-littlearm -B arm \
		--rename-section .data=.bootloader_image,alloc,load,readonly,code,contents \
		"$(BOOTLOADER_BUILD_DIR)/vesc_bootloader_at32f435.bin" \
		"$(COMBINED_BOOTLOADER_OBJ)"
	$(V1) "$(ARM_SDK_PREFIX)ld" -T "$(MAKE_DIR)/combined_debug.ld" \
		-o "$(COMBINED_DEBUG_ELF)" \
		"$(COMBINED_APP_OBJ)" "$(COMBINED_BOOTLOADER_OBJ)"
	$(V1) "$(ARM_SDK_PREFIX)objcopy" -O ihex \
		"$(COMBINED_DEBUG_ELF)" "$(COMBINED_DEBUG_HEX)"
	$(V1) "$(ARM_SDK_PREFIX)objcopy" -O binary --gap-fill 0xFF \
		"$(COMBINED_DEBUG_ELF)" "$(COMBINED_DEBUG_BIN)"
	@echo "Combined debug image: $(COMBINED_DEBUG_HEX)"

.PHONY: all_fw all_fw_clean
all_fw: fw_72_240DHP fw_GK72260 fw_hw_40_6
all_fw_clean: fw_72_240DHP_clean fw_GK72260_clean fw_hw_40_6_clean

##############################
#
# Packaging
#
##############################

.PHONY: all_fw_package
all_fw_package:
	$(error Packaging is disabled until the AT32 bootloader address and package format are implemented)

.PHONY: all_fw_package_clean
all_fw_package_clean:
	$(V0) @echo " CLEAN        $(ROOT_DIR)/package/*"
ifneq ($(OSFAMILY), windows)
	$(V1) [ ! -d "$(ROOT_DIR)/package/" ] || $(RM) -rf $(ROOT_DIR)/package/*
else
	$(V1) powershell -noprofile -command "& {if (Test-Path $(ROOT_DIR)/package/*) {Remove-Item -Recurse $(ROOT_DIR)/package/*}}"
endif


##############################
#
# Unit Tests
#
##############################

ALL_UNITTESTS := utils_math

UT_OUT_DIR := $(BUILD_DIR)/unit_tests

$(UT_OUT_DIR):
	$(V1) $(MKDIR) $@

.PHONY: all_ut
all_ut: $(addsuffix _elf, $(addprefix ut_, $(ALL_UNITTESTS))) $(ALL_PYTHON_UNITTESTS)

.PHONY: all_ut_xml
all_ut_xml: $(addsuffix _xml, $(addprefix ut_, $(ALL_UNITTESTS)))

.PHONY: all_ut_run
all_ut_run: $(addsuffix _run, $(addprefix ut_, $(ALL_UNITTESTS))) $(ALL_PYTHON_UNITTESTS)

.PHONY: all_ut_gcov
all_ut_gcov: | $(addsuffix _gcov, $(addprefix ut_, $(ALL_UNITTESTS)))

.PHONY: all_ut_clean
all_ut_clean:
	$(V0) @echo " CLEAN      $@"
	$(V1) [ ! -d "$(UT_OUT_DIR)" ] || $(RM) -r "$(UT_OUT_DIR)"

# $(1) = Unit test name
define UT_TEMPLATE
.PHONY: ut_$(1)
ut_$(1): ut_$(1)_run
ut_$(1)_gcov: | ut_$(1)_xml

ut_$(1)_%: TARGET=$(1)
ut_$(1)_%: OUTDIR=$(UT_OUT_DIR)/$$(TARGET)
ut_$(1)_%: UT_ROOT_DIR=$(ROOT_DIR)/tests/$(1)
ut_$(1)_%: $$(UT_OUT_DIR)
	$(V1) $(MKDIR) $(UT_OUT_DIR)/$(1)
	$(V1) cd $$(UT_ROOT_DIR) && \
		$$(MAKE) -r --no-print-directory \
		BUILD_TYPE=ut \
		TCHAIN_PREFIX="" \
		REMOVE_CMD="$(RM)" \
		\
		MAKE_INC_DIR=$(MAKE_INC_DIR) \
		ROOT_DIR=$(ROOT_DIR) \
		TARGET=$$(TARGET) \
		OUTDIR=$$(OUTDIR) \
		\
		GTEST_DIR=$(GTEST_DIR) \
		\
		$$*

.PHONY: ut_$(1)_clean
ut_$(1)_clean: TARGET=$(1)
ut_$(1)_clean: OUTDIR=$(UT_OUT_DIR)/$$(TARGET)
ut_$(1)_clean:
	$(V0) @echo " CLEAN      $(1)"
	$(V1) [ ! -d "$$(OUTDIR)" ] || $(RM) -r "$$(OUTDIR)"
endef

# Expand the unittest rules
$(foreach ut, $(ALL_UNITTESTS), $(eval $(call UT_TEMPLATE,$(ut))))

# Disable parallel make when the all_ut_run target is requested otherwise the TAP/XML
# output is interleaved with the rest of the make output.
ifneq ($(strip $(filter all_ut_run,$(MAKECMDGOALS))),)
.NOTPARALLEL:
$(info *NOTE*     Parallel make disabled by all_ut_run target so we have sane console output)
endif
