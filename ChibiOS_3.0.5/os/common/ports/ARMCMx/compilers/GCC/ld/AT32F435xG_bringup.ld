/*
 * AT32F435 xG memory map for the standalone ChibiOS bring-up image.
 *
 * This is deliberately not the VESC bootloader/application layout. It links
 * a direct-SWD test image at 0x08000000 and treats the 384 KiB SRAM as one
 * contiguous allocation. The 0x10000000 alias is not exposed as ram4 because
 * it aliases the first 64 KiB of this same SRAM on AT32F435/437.
 */

MEMORY
{
    flash : org = 0x08000000, len = 1M
    ram0  : org = 0x20000000, len = 384K
    ram1  : org = 0x00000000, len = 0
    ram2  : org = 0x00000000, len = 0
    ram3  : org = 0x00000000, len = 0
    ram4  : org = 0x00000000, len = 0
    ram5  : org = 0x00000000, len = 0
    ram6  : org = 0x00000000, len = 0
    ram7  : org = 0x00000000, len = 0
}

REGION_ALIAS("MAIN_STACK_RAM", ram0);
REGION_ALIAS("PROCESS_STACK_RAM", ram0);
REGION_ALIAS("DATA_RAM", ram0);
REGION_ALIAS("BSS_RAM", ram0);

INCLUDE rules.ld
