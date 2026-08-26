#ifndef VESC_FLASH_LAYOUT_H
#define VESC_FLASH_LAYOUT_H

#include <stdint.h>

/* AT32F435RGT7: two 512 KiB flash banks, 2 KiB erase sectors. */
#define VESC_FLASH_BASE                 0x08000000U
#define VESC_FLASH_END                  0x08100000U
#define VESC_FLASH_ERASE_SIZE           0x00000800U
#define VESC_FLASH_BLOCK_SIZE           0x00010000U

#define VESC_APP_BASE                   VESC_FLASH_BASE
#define VESC_APP_REGION_SIZE            0x00080000U
#define VESC_APP_IMAGE_MAX_SIZE         (VESC_APP_REGION_SIZE - 8U)

#define VESC_OTA_STAGING_BASE           0x08080000U
#define VESC_OTA_STAGING_SIZE           0x00060000U
#define VESC_OTA_HEADER_SIZE            6U
#define VESC_OTA_PAYLOAD_MAX_SIZE       (VESC_OTA_STAGING_SIZE - VESC_OTA_HEADER_SIZE)

#define VESC_BOOTLOADER_BASE            0x080E0000U
#define VESC_BOOTLOADER_SIZE            0x00020000U

#if (VESC_APP_BASE + VESC_APP_REGION_SIZE) != VESC_OTA_STAGING_BASE
#error "Application and OTA staging regions are not contiguous"
#endif
#if (VESC_OTA_STAGING_BASE + VESC_OTA_STAGING_SIZE) != VESC_BOOTLOADER_BASE
#error "OTA staging and bootloader regions are not contiguous"
#endif
#if (VESC_BOOTLOADER_BASE + VESC_BOOTLOADER_SIZE) != VESC_FLASH_END
#error "Bootloader region does not end at the end of flash"
#endif

#if (VESC_FLASH_BLOCK_SIZE % VESC_FLASH_ERASE_SIZE) != 0U
#error "Flash block size must contain complete erase sectors"
#endif

#endif
