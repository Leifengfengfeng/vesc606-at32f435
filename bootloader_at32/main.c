/*
 * VESC tail bootloader for AT32F435RGT7.
 *
 * The OTA container, CRC16 and Heatshrink format are kept compatible with
 * vedderb/bldc-bootloader. Hardware access is native AT32 firmware library.
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "at32f435_437_conf.h"
#include "buffer.h"
#include "crc.h"
#include "flash_layout.h"
#include "heatshrink_decoder.h"

#define OTA_RESULT_IMAGE_TOO_LARGE       ((int16_t)-1)
#define OTA_RESULT_EMPTY_IMAGE           ((int16_t)-2)
#define OTA_RESULT_BAD_CRC               ((int16_t)-3)

#define LED_GREEN                        0
#define LED_RED                          1
#define LED_GREEN_PIN                    GPIO_PINS_5
#define LED_RED_PIN                      GPIO_PINS_7

#define LED_GREEN_ON()                   gpio_bits_set(GPIOB, LED_GREEN_PIN)
#define LED_GREEN_OFF()                  gpio_bits_reset(GPIOB, LED_GREEN_PIN)
#define LED_RED_ON()                     gpio_bits_set(GPIOB, LED_RED_PIN)
#define LED_RED_OFF()                    gpio_bits_reset(GPIOB, LED_RED_PIN)

/*
 * Persistent debugger observability for the short-lived bootloader. These
 * variables are intentionally global and volatile: let the bootloader run at
 * full speed, stop at bootloader_reset(), and inspect the completed snapshots.
 */
#define AT32_BL_PHASE_ENTERED             1U
#define AT32_BL_PHASE_HEADER_VALID         2U
#define AT32_BL_PHASE_ERASING              3U
#define AT32_BL_PHASE_PROGRAMMING          4U
#define AT32_BL_PHASE_COMPLETE             5U
#define AT32_BL_PHASE_FAILED               6U

#define AT32_BL_ERASE_NONE                 0U
#define AT32_BL_ERASE_SECTOR               1U
#define AT32_BL_ERASE_BLOCK                2U

volatile uint32_t at32_bl_phase;
volatile uint32_t at32_bl_attempt;
volatile int32_t at32_bl_result;
volatile uint32_t at32_bl_reset_requested;

volatile uint32_t at32_bl_image_size;
volatile uint32_t at32_bl_image_compressed;
volatile uint32_t at32_bl_erase_length;
volatile uint32_t at32_bl_erase_address;
volatile uint32_t at32_bl_erase_kind;
volatile uint32_t at32_bl_erase_completed;
volatile uint32_t at32_bl_erase_status;

volatile uint32_t at32_bl_flash_sts_initial;
volatile uint32_t at32_bl_flash_sts2_initial;
volatile uint32_t at32_bl_flash_ctrl_initial;
volatile uint32_t at32_bl_flash_ctrl2_initial;
volatile uint32_t at32_bl_flash_epps0;
volatile uint32_t at32_bl_flash_epps1;
volatile uint32_t at32_bl_flash_usd;

volatile uint32_t at32_bl_flash_sts_before;
volatile uint32_t at32_bl_flash_sts2_before;
volatile uint32_t at32_bl_flash_ctrl_before;
volatile uint32_t at32_bl_flash_ctrl2_before;
volatile uint32_t at32_bl_flash_sts_after;
volatile uint32_t at32_bl_flash_sts2_after;
volatile uint32_t at32_bl_flash_ctrl_after;
volatile uint32_t at32_bl_flash_ctrl2_after;

volatile uint32_t at32_bl_first_failure_valid;
volatile uint32_t at32_bl_first_failure_attempt;
volatile uint32_t at32_bl_first_failure_address;
volatile uint32_t at32_bl_first_failure_kind;
volatile uint32_t at32_bl_first_failure_status;
volatile uint32_t at32_bl_first_failure_sts;
volatile uint32_t at32_bl_first_failure_sts2;
volatile uint32_t at32_bl_first_failure_ctrl;
volatile uint32_t at32_bl_first_failure_ctrl2;

static heatshrink_decoder hsd;
static const uint8_t *const new_app_addr =
	(const uint8_t *)VESC_OTA_STAGING_BASE;

static void bootloader_reset(void) __attribute__((noreturn));
static void flash_flags_clear_all(void);
static flash_status_type erase_app_bytes(uint32_t bytes);
static flash_status_type write_app_bytes(uint32_t offset,
	const uint8_t *data, uint32_t len);
static int16_t write_new_app(void);
static void blink_led(int led, int blinks);
static void sleep_ms_approx(int time);

/* Required by __libc_init_array in the vendor GCC startup. */
void _init(void) {
}

void _fini(void) {
}

static void bootloader_reset(void) {
	at32_bl_reset_requested = 1U;
	__disable_irq();
	__DSB();
	NVIC_SystemReset();
	for (;;) {
	}
}

static void flash_flags_clear_all(void) {
	flash_flag_clear(FLASH_BANK1_ODF_FLAG | FLASH_BANK1_PRGMERR_FLAG |
		FLASH_BANK1_EPPERR_FLAG);
	flash_flag_clear(FLASH_BANK2_ODF_FLAG | FLASH_BANK2_PRGMERR_FLAG |
		FLASH_BANK2_EPPERR_FLAG);
}

static flash_status_type erase_app_bytes(uint32_t bytes) {
	if (bytes == 0U || bytes > VESC_APP_REGION_SIZE) {
		return FLASH_PROGRAM_ERROR;
	}

	uint32_t erase_len = (bytes + VESC_FLASH_ERASE_SIZE - 1U) &
		~(VESC_FLASH_ERASE_SIZE - 1U);
	if (erase_len < bytes || erase_len > VESC_APP_REGION_SIZE) {
		return FLASH_PROGRAM_ERROR;
	}

	flash_unlock();
	flash_flags_clear_all();
	at32_bl_phase = AT32_BL_PHASE_ERASING;
	at32_bl_erase_length = erase_len;
	at32_bl_erase_completed = 0U;

	flash_status_type status = FLASH_OPERATE_DONE;
	uint32_t offset = 0U;
	while (offset < erase_len) {
		uint32_t address = VESC_APP_BASE + offset;
		uint32_t remaining = erase_len - offset;
		at32_bl_erase_address = address;
		at32_bl_erase_kind = AT32_BL_ERASE_NONE;
		at32_bl_flash_sts_before = FLASH->sts;
		at32_bl_flash_sts2_before = FLASH->sts2;
		at32_bl_flash_ctrl_before = FLASH->ctrl;
		at32_bl_flash_ctrl2_before = FLASH->ctrl2;
		wdt_counter_reload();
		if ((address & (VESC_FLASH_BLOCK_SIZE - 1U)) == 0U &&
			remaining >= VESC_FLASH_BLOCK_SIZE) {
			at32_bl_erase_kind = AT32_BL_ERASE_BLOCK;
			status = flash_block_erase(address);
			offset += VESC_FLASH_BLOCK_SIZE;
		} else {
			at32_bl_erase_kind = AT32_BL_ERASE_SECTOR;
			status = flash_sector_erase(address);
			offset += VESC_FLASH_ERASE_SIZE;
		}
		at32_bl_erase_status = (uint32_t)status;
		at32_bl_flash_sts_after = FLASH->sts;
		at32_bl_flash_sts2_after = FLASH->sts2;
		at32_bl_flash_ctrl_after = FLASH->ctrl;
		at32_bl_flash_ctrl2_after = FLASH->ctrl2;

		if (status != FLASH_OPERATE_DONE) {
			if (at32_bl_first_failure_valid == 0U) {
				at32_bl_first_failure_valid = 1U;
				at32_bl_first_failure_attempt = at32_bl_attempt;
				at32_bl_first_failure_address = address;
				at32_bl_first_failure_kind = at32_bl_erase_kind;
				at32_bl_first_failure_status = (uint32_t)status;
				at32_bl_first_failure_sts = at32_bl_flash_sts_after;
				at32_bl_first_failure_sts2 = at32_bl_flash_sts2_after;
				at32_bl_first_failure_ctrl = at32_bl_flash_ctrl_after;
				at32_bl_first_failure_ctrl2 = at32_bl_flash_ctrl2_after;
			}
			break;
		}
		at32_bl_erase_completed = offset;
	}

	flash_lock();
	return status;
}

static flash_status_type write_app_bytes(uint32_t offset,
		const uint8_t *data, uint32_t len) {
	if ((len > 0U && data == NULL) || offset > VESC_APP_IMAGE_MAX_SIZE ||
		len > (VESC_APP_IMAGE_MAX_SIZE - offset)) {
		return FLASH_PROGRAM_ERROR;
	}

	for (uint32_t i = 0U; i < len; i++) {
		if ((i & 0xFFU) == 0U) {
			wdt_counter_reload();
		}
		flash_status_type status = flash_byte_program(
			VESC_APP_BASE + offset + i, data[i]);
		if (status != FLASH_OPERATE_DONE) {
			return status;
		}
	}

	return FLASH_OPERATE_DONE;
}

static int16_t write_new_app(void) {
	int32_t index = 0;
	uint32_t size = buffer_get_uint32(new_app_addr, &index);
	uint16_t crc_app = buffer_get_uint16(new_app_addr, &index);

	bool is_compressed = false;
	if ((size >> 24U) == 0xCCU) {
		is_compressed = true;
		size &= 0x00FFFFFFU;
	}
	at32_bl_image_size = size;
	at32_bl_image_compressed = is_compressed ? 1U : 0U;

	if (size > VESC_OTA_PAYLOAD_MAX_SIZE) {
		return OTA_RESULT_IMAGE_TOO_LARGE;
	}

	if (size == 0U) {
		return OTA_RESULT_EMPTY_IMAGE;
	}

	uint16_t crc_calc = crc16((unsigned char *)(new_app_addr + index), size);
	if (crc_calc != crc_app) {
		return OTA_RESULT_BAD_CRC;
	}
	at32_bl_phase = AT32_BL_PHASE_HEADER_VALID;

	flash_status_type flash_status;
	if (is_compressed) {
		flash_status = erase_app_bytes(VESC_APP_REGION_SIZE);
	} else {
		flash_status = erase_app_bytes(size);
	}
	if (flash_status != FLASH_OPERATE_DONE) {
		return (int16_t)flash_status;
	}

	flash_unlock();
	flash_flags_clear_all();
	at32_bl_phase = AT32_BL_PHASE_PROGRAMMING;
	if (is_compressed) {
		heatshrink_decoder_reset(&hsd);

		uint32_t compressed_size = size;
		size_t count = 0U;
		uint32_t sunk = 0U;
		uint32_t polled = 0U;
		uint8_t *input = (uint8_t *)(new_app_addr + index);

		while (sunk < compressed_size) {
			HSD_sink_res sink_res = heatshrink_decoder_sink(&hsd,
					&input[sunk], compressed_size - sunk, &count);
			if (sink_res < 0) {
				flash_lock();
				return (int16_t)sink_res;
			}

			sunk += (uint32_t)count;
			if (sunk == compressed_size) {
				heatshrink_decoder_finish(&hsd);
			}

			HSD_poll_res poll_res;
			do {
				uint8_t chunk[16];
				poll_res = heatshrink_decoder_poll(&hsd, chunk,
						sizeof(chunk), &count);
				if (poll_res < 0) {
					flash_lock();
					return (int16_t)poll_res;
				}

				flash_status = write_app_bytes(polled, chunk,
						(uint32_t)count);
				if (flash_status != FLASH_OPERATE_DONE) {
					flash_lock();
					return (int16_t)flash_status;
				}
				polled += (uint32_t)count;
			} while (poll_res == HSDR_POLL_MORE);

			if (sunk == compressed_size) {
				heatshrink_decoder_finish(&hsd);
			}
			wdt_counter_reload();
		}
	} else {
		flash_status = write_app_bytes(0U, new_app_addr + index, size);
	}
	flash_lock();

	if (flash_status == FLASH_OPERATE_DONE) {
		at32_bl_phase = AT32_BL_PHASE_COMPLETE;
	}
	return (int16_t)flash_status;
}

static void blink_led(int led, int blinks) {
	for (int i = 0; i < blinks; i++) {
		if (led == LED_GREEN) {
			LED_GREEN_ON();
		} else {
			LED_RED_ON();
		}
		sleep_ms_approx(200);
		if (led == LED_GREEN) {
			LED_GREEN_OFF();
		} else {
			LED_RED_OFF();
		}
		sleep_ms_approx(200);
		wdt_counter_reload();
	}
}

static void sleep_ms_approx(int time) {
	for (volatile int i = 0; i < time * 1000; i++) {
		__NOP();
	}
}

int main(void) {
	SCB->VTOR = VESC_BOOTLOADER_BASE;
	__DSB();
	__ISB();

	crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
	gpio_init_type gpio;
	gpio_default_para_init(&gpio);
	gpio.gpio_pins = LED_GREEN_PIN | LED_RED_PIN;
	gpio.gpio_mode = GPIO_MODE_OUTPUT;
	gpio.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
	gpio.gpio_pull = GPIO_PULL_NONE;
	gpio.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
	gpio_init(GPIOB, &gpio);
	LED_GREEN_OFF();
	LED_RED_OFF();

	at32_bl_phase = AT32_BL_PHASE_ENTERED;
	at32_bl_flash_sts_initial = FLASH->sts;
	at32_bl_flash_sts2_initial = FLASH->sts2;
	at32_bl_flash_ctrl_initial = FLASH->ctrl;
	at32_bl_flash_ctrl2_initial = FLASH->ctrl2;
	at32_bl_flash_epps0 = FLASH->epps0;
	at32_bl_flash_epps1 = FLASH->epps1;
	at32_bl_flash_usd = FLASH->usd;

	for (int attempt = 0; attempt < 5; attempt++) {
		at32_bl_attempt = (uint32_t)attempt;
		int16_t result = write_new_app();
		at32_bl_result = (int32_t)result;
		if (result == OTA_RESULT_IMAGE_TOO_LARGE) {
			blink_led(LED_RED, 3);
			bootloader_reset();
		} else if (result == OTA_RESULT_EMPTY_IMAGE) {
			blink_led(LED_RED, 4);
			bootloader_reset();
		} else if (result == OTA_RESULT_BAD_CRC) {
			blink_led(LED_RED, 5);
			bootloader_reset();
		} else if (result == (int16_t)FLASH_OPERATE_DONE) {
			blink_led(LED_GREEN, 3);
			bootloader_reset();
		}

		at32_bl_phase = AT32_BL_PHASE_FAILED;

		blink_led(LED_RED, 1);
	}

	sleep_ms_approx(2000);
	blink_led(LED_RED, 8);
	bootloader_reset();
}
