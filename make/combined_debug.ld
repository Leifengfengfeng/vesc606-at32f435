OUTPUT_FORMAT("elf32-littlearm")
OUTPUT_ARCH(arm)
ENTRY(_combined_app_start)

MEMORY
{
    APP  (rx) : ORIGIN = 0x08000000, LENGTH = 512K
    BOOT (rx) : ORIGIN = 0x080E0000, LENGTH = 128K
}

SECTIONS
{
    _combined_app_start = ORIGIN(APP);

    .app_image ORIGIN(APP) :
    {
        KEEP(*(.app_image))
    } > APP

    .bootloader_image ORIGIN(BOOT) :
    {
        KEEP(*(.bootloader_image))
    } > BOOT

    /DISCARD/ :
    {
        *(.ARM.attributes)
        *(.comment*)
        *(.note*)
    }
}

ASSERT(SIZEOF(.app_image) <= LENGTH(APP),
       "combined debug APP image exceeds 512 KiB")
ASSERT(SIZEOF(.bootloader_image) <= LENGTH(BOOT),
       "combined debug bootloader exceeds 128 KiB")
ASSERT(ADDR(.bootloader_image) == 0x080E0000,
       "combined debug bootloader is not at 0x080E0000")
