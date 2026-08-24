/*
	Copyright 2016 - 2022 Benjamin Vedder	benjamin@vedder.se

	This file is part of the VESC firmware.

	The VESC firmware is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    The VESC firmware is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <http://www.gnu.org/licenses/>.
    */

#pragma GCC optimize ("Os")

#include "flash_helper.h"
#include "ch.h"
#include "hal.h"
#include "at32f435_437_conf.h"
#include "comm_usb_serial.h"
#include "utils_sys.h"
#include "mc_interface.h"
#include "timeout.h"
#include "hw.h"
#include "crc.h"
#include "buffer.h"
#include <string.h>

#ifdef USE_LISPBM
#include "lispif.h"
#endif

/*
 * Defines
 */
#define FLASH_SECTORS							12
#define BOOTLOADER_BASE							11
#define APP_BASE								0
#define NEW_APP_BASE							8
#define NEW_APP_SECTORS							3
#define APP_MAX_SIZE							(1024 * 128 * 4 - 8) // Note that the bootloader needs 8 extra bytes
#define QMLUI_BASE								9
#define LISP_BASE								10
#define LISP_CONST_BASE							8
#define QMLUI_MAX_SIZE							(1024 * 128 - 8)
#define LISP_MAX_SIZE							(1024 * 128 - 8)
#define AT32_FLASH_SECTOR_SIZE					((uint32_t)0x0800)
#define FLASH_HELPER_INVALID_ARGUMENT			((uint16_t)101)

// Base address of the Flash sectors
#define ADDR_FLASH_SECTOR_0    					((uint32_t)0x08000000) // Base @ of Sector 0, 16 Kbytes
#define ADDR_FLASH_SECTOR_1    					((uint32_t)0x08004000) // Base @ of Sector 1, 16 Kbytes
#define ADDR_FLASH_SECTOR_2    					((uint32_t)0x08008000) // Base @ of Sector 2, 16 Kbytes
#define ADDR_FLASH_SECTOR_3						((uint32_t)0x0800C000) // Base @ of Sector 3, 16 Kbytes
#define ADDR_FLASH_SECTOR_4    					((uint32_t)0x08010000) // Base @ of Sector 4, 64 Kbytes
#define ADDR_FLASH_SECTOR_5    					((uint32_t)0x08020000) // Base @ of Sector 5, 128 Kbytes
#define ADDR_FLASH_SECTOR_6     				((uint32_t)0x08040000) // Base @ of Sector 6, 128 Kbytes
#define ADDR_FLASH_SECTOR_7     				((uint32_t)0x08060000) // Base @ of Sector 7, 128 Kbytes
#define ADDR_FLASH_SECTOR_8     				((uint32_t)0x08080000) // Base @ of Sector 8, 128 Kbytes
#define ADDR_FLASH_SECTOR_9 				    ((uint32_t)0x080A0000) // Base @ of Sector 9, 128 Kbytes
#define ADDR_FLASH_SECTOR_10				    ((uint32_t)0x080C0000) // Base @ of Sector 10, 128 Kbytes
#define ADDR_FLASH_SECTOR_11				    ((uint32_t)0x080E0000) // Base @ of Sector 11, 128 Kbytes

#define VECTOR_TABLE_ADDRESS					((uint32_t*)ADDR_FLASH_SECTOR_0)
#define VECTOR_TABLE_SIZE						((uint32_t)(ADDR_FLASH_SECTOR_1 - ADDR_FLASH_SECTOR_0))
#define EEPROM_EMULATION_SIZE					((uint32_t)(ADDR_FLASH_SECTOR_4 - ADDR_FLASH_SECTOR_2))

#define APP_START_ADDRESS						((uint32_t*)(ADDR_FLASH_SECTOR_3))
#define APP_SIZE								((uint32_t)(APP_MAX_SIZE - VECTOR_TABLE_SIZE - EEPROM_EMULATION_SIZE))

#define	APP_CRC_WAS_CALCULATED_FLAG				((uint32_t)0x00000000)
#define	APP_CRC_WAS_CALCULATED_FLAG_ADDRESS		((uint32_t*)(ADDR_FLASH_SECTOR_0 + APP_MAX_SIZE - 8))
#define APP_CRC_ADDRESS							((uint32_t*)(ADDR_FLASH_SECTOR_0 + APP_MAX_SIZE - 4))

typedef struct {
	uint32_t crc_flag;
	uint32_t crc;
} crc_info_t;

// Make sure the app image has the CRC bits set to '1' to later write the flag and CRC.
const crc_info_t __attribute__((section (".crcinfo"))) crc_info = {0xFFFFFFFF, 0xFFFFFFFF};

// Private functions
static uint16_t erase_region(uint32_t base, uint32_t len);
static uint16_t write_data(uint32_t base, uint8_t *data, uint32_t len);
static bool range_is_valid(uint32_t base, uint32_t len,
		uint32_t region_base, uint32_t region_len);
static void clear_flash_flags(void);
static uint16_t flash_status_to_result(flash_status_type status);
static void qmlui_check(int ind);

// Private variables
typedef struct {
	bool check_done;
	bool ok;
} _code_checks;

static _code_checks code_checks[3] = {0};
static int code_sectors[3] = {QMLUI_BASE, LISP_BASE, LISP_CONST_BASE};

// Private constants
static const uint32_t flash_addr[FLASH_SECTORS] = {
		ADDR_FLASH_SECTOR_0,
		ADDR_FLASH_SECTOR_1,
		ADDR_FLASH_SECTOR_2,
		ADDR_FLASH_SECTOR_3,
		ADDR_FLASH_SECTOR_4,
		ADDR_FLASH_SECTOR_5,
		ADDR_FLASH_SECTOR_6,
		ADDR_FLASH_SECTOR_7,
		ADDR_FLASH_SECTOR_8,
		ADDR_FLASH_SECTOR_9,
		ADDR_FLASH_SECTOR_10,
		ADDR_FLASH_SECTOR_11
};
uint16_t flash_helper_erase_new_app(uint32_t new_app_size) {
#ifdef USE_LISPBM
	lispif_stop();
#endif

	const uint32_t region_size = NEW_APP_SECTORS * 128U * 1024U;
	if (new_app_size > region_size) {
		return FLASH_HELPER_INVALID_ARGUMENT;
	}

	return erase_region(flash_addr[NEW_APP_BASE], new_app_size);
}

uint16_t flash_helper_erase_bootloader(void) {
	return erase_region(flash_addr[BOOTLOADER_BASE], 128U * 1024U);
}

uint16_t flash_helper_write_new_app_data(uint32_t offset, uint8_t *data, uint32_t len) {
	const uint32_t region_size = NEW_APP_SECTORS * 128U * 1024U;
	if (!range_is_valid(flash_addr[NEW_APP_BASE] + offset, len,
			flash_addr[NEW_APP_BASE], region_size)) {
		return FLASH_HELPER_INVALID_ARGUMENT;
	}
	return write_data(flash_addr[NEW_APP_BASE] + offset, data, len);
}

uint16_t flash_helper_erase_code(int ind) {
	if (ind < 0 || ind >= (int)(sizeof(code_sectors) / sizeof(code_sectors[0]))) {
		return FLASH_HELPER_INVALID_ARGUMENT;
	}

#ifdef USE_LISPBM
	if (ind == CODE_IND_LISP || ind == CODE_IND_LISP_CONST) {
		lispif_stop();
	}
#endif

	uint8_t *ptr = flash_helper_code_data_raw(ind);

	bool has_data = false;
	for (int i = 0;i < (1024 * 128); i++) {
		if (*ptr != 0xFF) {
			has_data = true;
			break;
		}
	}

	if (!has_data) {
		return FLASH_HELPER_OK;
	}

	code_checks[ind].check_done = false;
	code_checks[ind].ok = false;
	return erase_region(flash_addr[code_sectors[ind]], 128U * 1024U);
}

uint16_t flash_helper_write_code(int ind, uint32_t offset, uint8_t *data, uint32_t len) {
	if (ind < 0 || ind >= (int)(sizeof(code_sectors) / sizeof(code_sectors[0]))) {
		return FLASH_HELPER_INVALID_ARGUMENT;
	}
	if (!range_is_valid(flash_addr[code_sectors[ind]] + offset, len,
			flash_addr[code_sectors[ind]], 128U * 1024U)) {
		return FLASH_HELPER_INVALID_ARGUMENT;
	}
	code_checks[ind].check_done = false;
	code_checks[ind].ok = false;
	return write_data(flash_addr[code_sectors[ind]] + offset, data, len);
}

uint8_t* flash_helper_code_data(int ind) {
	if (ind < 0 || ind >= (int)(sizeof(code_sectors) / sizeof(code_sectors[0]))) {
		return 0;
	}
	qmlui_check(ind);

	if (code_checks[ind].check_done && code_checks[ind].ok) {
		return (uint8_t*)(flash_addr[code_sectors[ind]]) + 8;
	} else {
		return 0;
	}
}

uint8_t* flash_helper_code_data_raw(int ind) {
	if (ind < 0 || ind >= (int)(sizeof(code_sectors) / sizeof(code_sectors[0]))) {
		return 0;
	}
	return (uint8_t*)flash_addr[code_sectors[ind]];
}

uint32_t flash_helper_code_size(int ind) {
	if (ind < 0 || ind >= (int)(sizeof(code_sectors) / sizeof(code_sectors[0]))) {
		return 0;
	}
	qmlui_check(ind);

	if (code_checks[ind].check_done && code_checks[ind].ok) {
		uint8_t *base = (uint8_t*)(flash_addr[code_sectors[ind]]);
		int32_t index = 0;
		return buffer_get_uint32(base, &index);
	} else {
		return 0;
	}
}

uint16_t flash_helper_code_flags(int ind) {
	if (ind < 0 || ind >= (int)(sizeof(code_sectors) / sizeof(code_sectors[0]))) {
		return 0;
	}
	qmlui_check(ind);

	if (code_checks[ind].check_done && code_checks[ind].ok) {
		uint8_t *base = (uint8_t*)(flash_addr[code_sectors[ind]]);
		int32_t index = 6;
		return buffer_get_uint16(base, &index);
	} else {
		return 0;
	}
}

/**
 * Stop the system and jump to the bootloader.
 */
void flash_helper_jump_to_bootloader(void) {
	typedef void (*pFunction)(void);

	mc_interface_release_motor_override();
	comm_usb_serial_stop();

	sdStop(&HW_UART_DEV);
	palSetPadMode(HW_UART_TX_PORT, HW_UART_TX_PIN, PAL_MODE_INPUT);
	palSetPadMode(HW_UART_RX_PORT, HW_UART_RX_PIN, PAL_MODE_INPUT);

	// Disable watchdog
	timeout_configure_IWDT_slowest();

	chSysDisable();

	pFunction jump_to_bootloader;

	// Variable that will be loaded with the start address of the application
	volatile uint32_t* jump_address;
	const volatile uint32_t* bootloader_address = (volatile uint32_t*)0x080E0000;

	// Get jump address from application vector table
	jump_address = (volatile uint32_t*) bootloader_address[1];

	// Load this address into function pointer
	jump_to_bootloader = (pFunction) jump_address;

	// Clear pending interrupts
	SCB->ICSR = SCB_ICSR_PENDSVCLR_Msk;

	// Disable all interrupts
	for(int i = 0;i < 8;i++) {
		NVIC->ICER[i] = NVIC->IABR[i];
	}

	// Set stack pointer
	__set_MSP((uint32_t) (bootloader_address[0]));

	// Jump to the bootloader
	jump_to_bootloader();
}

uint8_t* flash_helper_get_sector_address(uint32_t fsector) {
	/* AT32 uses address-based 2 KiB sectors. This compatibility API now
	 * accepts the VESC logical region index (0..11). */
	if (fsector < FLASH_SECTORS) {
		return (uint8_t *)flash_addr[fsector];
	}

	return 0;
}

/**
  * @brief  Compute the CRC of the application code to verify its integrity
  * @retval FAULT_CODE_NONE or FAULT_CODE_FLASH_CORRUPTION
  */
uint32_t flash_helper_verify_flash_memory(void) {
	uint32_t crc;
	// Look for a flag indicating that the CRC was previously computed.
	// If it is blank (0xFFFFFFFF), calculate and store the CRC.
	if(APP_CRC_WAS_CALCULATED_FLAG_ADDRESS[0] == APP_CRC_WAS_CALCULATED_FLAG) {
		crm_periph_clock_enable(CRM_CRC_PERIPH_CLOCK, TRUE);
		crc32_reset();

		// compute vector table (sector 0)
		crc32(VECTOR_TABLE_ADDRESS, (VECTOR_TABLE_SIZE) / 4);

		// skip emulated EEPROM (sector 1 and 2)

		// compute application code
		crc = crc32(APP_START_ADDRESS, (APP_SIZE) / 4);

		crm_periph_clock_enable(CRM_CRC_PERIPH_CLOCK, FALSE);

		// A CRC over the full image should return zero.
		return (crc == 0) ? FAULT_CODE_NONE : FAULT_CODE_FLASH_CORRUPTION;
	} else {
		flash_unlock();
		clear_flash_flags();

		// Write the flag to indicate CRC has been computed.
		flash_status_type res = flash_word_program((uint32_t)APP_CRC_WAS_CALCULATED_FLAG_ADDRESS, APP_CRC_WAS_CALCULATED_FLAG);
		if (res != FLASH_OPERATE_DONE) {
			flash_lock();
			return FAULT_CODE_FLASH_CORRUPTION;
		}

		// Compute flash crc including the new flag
		crm_periph_clock_enable(CRM_CRC_PERIPH_CLOCK, TRUE);
		crc32_reset();

		// compute vector table (sector 0)
		crc32(VECTOR_TABLE_ADDRESS, (VECTOR_TABLE_SIZE) / 4);

		// skip emulated EEPROM (sector 1 and 2)

		// compute application code
		crc = crc32(APP_START_ADDRESS, (APP_SIZE - 4) / 4);

		crm_periph_clock_enable(CRM_CRC_PERIPH_CLOCK, FALSE);

		//Store CRC
		res = flash_word_program((uint32_t)APP_CRC_ADDRESS, crc);
		if (res != FLASH_OPERATE_DONE) {
			flash_lock();
			return FAULT_CODE_FLASH_CORRUPTION;
		}
		flash_lock();

		// reboot
		NVIC_SystemReset();
		return FAULT_CODE_NONE;
	}
}

uint32_t flash_helper_verify_flash_memory_chunk(void) {
	static uint32_t index = 0;
	uint32_t chunk_size = 1024;
	uint32_t res = FAULT_CODE_NONE;
	uint32_t crc = 0;
	uint32_t tot_bytes = VECTOR_TABLE_SIZE + APP_SIZE;

	// Make sure RCC_AHB1Periph_CRC is enabled
	if (index == 0) {
		crc32_reset();
	}

	if ((index + chunk_size) >= tot_bytes) {
		chunk_size = tot_bytes - index;
	}

	if (index < VECTOR_TABLE_SIZE) {
		crc32(VECTOR_TABLE_ADDRESS + index / 4, chunk_size / 4);
	} else {
		crc = crc32(APP_START_ADDRESS + (index - VECTOR_TABLE_SIZE) / 4, chunk_size / 4);
	}

	index += chunk_size;
	if (index >= tot_bytes) {
		index = 0;
		if (crc != 0) {
			res = FAULT_CODE_FLASH_CORRUPTION;
		}
	}

	return res;
}

uint32_t flash_helper_app_crc(void) {
	return *APP_CRC_ADDRESS;
}

static uint16_t erase_region(uint32_t base, uint32_t len) {
	if (len == 0U) {
		return FLASH_HELPER_OK;
	}
	if ((base & (AT32_FLASH_SECTOR_SIZE - 1U)) != 0U ||
			!range_is_valid(base, len, ADDR_FLASH_SECTOR_0,
					ADDR_FLASH_SECTOR_11 + 128U * 1024U - ADDR_FLASH_SECTOR_0)) {
		return FLASH_HELPER_INVALID_ARGUMENT;
	}

	uint32_t erase_len = (len + AT32_FLASH_SECTOR_SIZE - 1U) &
			~(AT32_FLASH_SECTOR_SIZE - 1U);
	if (erase_len < len) {
		return FLASH_HELPER_INVALID_ARGUMENT;
	}

	mc_interface_ignore_input_both(5000);
	mc_interface_release_motor_override_both();

	if (!mc_interface_wait_for_motor_release_both(3.0)) {
		return 100;
	}

	flash_unlock();
	clear_flash_flags();
	utils_sys_lock_cnt();
	timeout_configure_IWDT_slowest();

	flash_status_type status = FLASH_OPERATE_DONE;
	for (uint32_t offset = 0U; offset < erase_len;
			offset += AT32_FLASH_SECTOR_SIZE) {
		status = flash_sector_erase(base + offset);
		if (status != FLASH_OPERATE_DONE) {
			break;
		}
	}

	flash_lock();
	timeout_configure_IWDT();
	mc_interface_ignore_input_both(100);
	utils_sys_unlock_cnt();
	return flash_status_to_result(status);
}

static uint16_t write_data(uint32_t base, uint8_t *data, uint32_t len) {
	if ((len > 0U && data == 0) ||
			!range_is_valid(base, len, ADDR_FLASH_SECTOR_0,
					ADDR_FLASH_SECTOR_11 + 128U * 1024U - ADDR_FLASH_SECTOR_0)) {
		return FLASH_HELPER_INVALID_ARGUMENT;
	}
	if (len == 0U) {
		return FLASH_HELPER_OK;
	}

	mc_interface_ignore_input_both(5000);
	mc_interface_release_motor_override_both();

	if (!mc_interface_wait_for_motor_release_both(3.0)) {
		return 100;
	}

	flash_unlock();
	clear_flash_flags();
	utils_sys_lock_cnt();
	timeout_configure_IWDT_slowest();

	for (uint32_t i = 0;i < len;i++) {
		flash_status_type status = flash_byte_program(base + i, data[i]);
		if (status != FLASH_OPERATE_DONE) {
			flash_lock();
			timeout_configure_IWDT();
			mc_interface_ignore_input_both(5000);
			utils_sys_unlock_cnt();
			return flash_status_to_result(status);
		}
	}

	flash_lock();
	timeout_configure_IWDT();
	mc_interface_ignore_input_both(100);
	utils_sys_unlock_cnt();

	return FLASH_HELPER_OK;
}

static bool range_is_valid(uint32_t base, uint32_t len,
		uint32_t region_base, uint32_t region_len) {
	if (base < region_base || base > (region_base + region_len)) {
		return false;
	}
	if (len > region_len) {
		return false;
	}
	return (base - region_base) <= (region_len - len);
}

static void clear_flash_flags(void) {
	flash_flag_clear(FLASH_BANK1_ODF_FLAG | FLASH_BANK1_PRGMERR_FLAG |
			FLASH_BANK1_EPPERR_FLAG);
	flash_flag_clear(FLASH_BANK2_ODF_FLAG | FLASH_BANK2_PRGMERR_FLAG |
			FLASH_BANK2_EPPERR_FLAG);
}

static uint16_t flash_status_to_result(flash_status_type status) {
	return status == FLASH_OPERATE_DONE ? FLASH_HELPER_OK : (uint16_t)status;
}

static void qmlui_check(int ind) {
	if (code_checks[ind].check_done) {
		return;
	}

	uint8_t *base = (uint8_t*)(flash_addr[code_sectors[ind]]);
	int32_t index = 0;
	uint32_t qmlui_len = buffer_get_uint32(base, &index);
	uint16_t qmlui_crc = buffer_get_uint16(base, &index);

	if (qmlui_len <= QMLUI_MAX_SIZE) {
		uint16_t crc_calc = crc16(base + index, qmlui_len + 2); // CRC includes the 2 byte flags
		code_checks[ind].ok = crc_calc == qmlui_crc;
	} else {
		code_checks[ind].ok = false;
	}

	code_checks[ind].check_done = true;
}

#define VESC_IF_NVM_REGION_SIZE	(ADDR_FLASH_SECTOR_11 - ADDR_FLASH_SECTOR_10)

/**
  * @brief  Reads len bytes to v from nvm at address
  * @param	v: array of bytes to which the result will be written
  * @param	len: number of bytes to read
  * @param	address: address of the first byte
  * @retval Boolean indicating success or failure
  */
bool flash_helper_read_nvm(uint8_t *v, unsigned int len, unsigned int address) {
	if ((len > 0U && v == 0) || address > VESC_IF_NVM_REGION_SIZE ||
			len > (VESC_IF_NVM_REGION_SIZE - address)) {
		return false;
	}

	memcpy(v, (uint8_t*)(ADDR_FLASH_SECTOR_11 + address), len);

	return true;
}

/**
  * @brief  Writes len bytes from v to nvm at address
  * @param	v: array of bytes to write
  * @param	len: number of bytes to write
  * @param	address: address of the first byte
  * @retval Boolean indicating success or failure
  */
bool flash_helper_write_nvm(uint8_t *v, unsigned int len, unsigned int address) {
	if ((len > 0U && v == 0) || address > VESC_IF_NVM_REGION_SIZE ||
			len > (VESC_IF_NVM_REGION_SIZE - address)) {
		return false;
	}

	uint16_t res = write_data(ADDR_FLASH_SECTOR_11 + address, v, len);

	return (res == FLASH_HELPER_OK);
}

/**
  * @brief  Erase region of NVM used by packages.
  * @retval Boolean indicating success or failure
  */
bool flash_helper_wipe_nvm(void) {
	return (erase_region(ADDR_FLASH_SECTOR_11,
			VESC_IF_NVM_REGION_SIZE) == FLASH_HELPER_OK);
}
