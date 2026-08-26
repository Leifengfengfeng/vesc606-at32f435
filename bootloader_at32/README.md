# VESC AT32F435 Tail Bootloader

This port targets only `AT32F435RGT7`. It preserves the VESC firmware-update
container used by VESC Tool (32-bit size, CRC16 and optional `0xCC`
Heatshrink payload), but uses the AT32 firmware library for flash, GPIO and
watchdog access.

## Flash contract

- Application: `0x08000000` through `0x0807FFFF` (512 KiB)
- OTA staging: `0x08080000` through `0x080DFFFF` (384 KiB)
- Bootloader: `0x080E0000` through `0x080FFFFF` (128 KiB)
- AT32 physical erase unit: 2 KiB

The shared constants are in `flash_layout.h` and must remain identical to the
copy in the application repository.

## Build and initial programming

Run `make` to generate `build/at32f435/vesc_bootloader_at32f435.hex`.
Program the HEX file with J-Link so its absolute `0x080E0000` address is
honored. Do not load the raw BIN at address zero.

Before the first OTA test, verify these vector words in the debugger:

- `*(uint32_t *)0x080E0000` is an aligned AT32 SRAM address.
- `*(uint32_t *)0x080E0004` is an odd Thumb address inside the bootloader
  region.

Red LED error codes are: 3 flashes for an oversized image, 4 for an empty
image, and 5 for CRC failure. Other Flash or decoder failures are retried in
the same way as the reference VESC bootloader. Three green flashes indicate
successful application programming.
