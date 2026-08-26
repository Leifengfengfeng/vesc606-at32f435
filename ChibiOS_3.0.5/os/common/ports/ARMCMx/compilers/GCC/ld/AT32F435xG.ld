/*
 * AT32F435RGT7 memory map for the VESC 6.06 application.
 *
 * Flash keeps the original VESC logical addresses. The two 16 KiB EEPROM
 * emulation pages are holes in the load image and are never linker targets.
 * AT32F435xG has two 512 KiB banks and 2 KiB physical erase sectors.
 *
 * With the factory EOPB0 setting, SRAM1 is a fixed 64 KiB physical memory
 * visible at both 0x10000000 and 0x20000000. It is assigned exclusively to
 * VESC .ram4/.libif through the 0x10000000 alias. General RAM starts at
 * SRAM2 (0x20010000), so the aliases can never overlap in the link image.
 */

MEMORY
{
    flash_vectors (rx) : org = 0x08000000, len = 16K
    eeprom_a      (r)   : org = 0x08004000, len = 16K
    eeprom_b      (r)   : org = 0x08008000, len = 16K
    flash_fast    (rx)  : org = 0x0800C000, len = 208K
    flash_main    (rx)  : org = 0x08040000, len = 256K - 16
    crcinfo       (r)   : org = 0x0807FFF0, len = 8

    ram0  (wx) : org = 0x20010000, len = 320K
    ram1  (wx) : org = 0x00000000, len = 0
    ram2  (wx) : org = 0x00000000, len = 0
    ram3  (wx) : org = 0x00000000, len = 0
    ram4  (wx) : org = 0x10000000, len = 62K
    libif (wx) : org = 0x1000F800, len = 2K
    ram5  (wx) : org = 0x00000000, len = 0
    ram6  (wx) : org = 0x00000000, len = 0
    ram7  (wx) : org = 0x00000000, len = 0
}

REGION_ALIAS("MAIN_STACK_RAM", ram0);
REGION_ALIAS("PROCESS_STACK_RAM", ram0);
REGION_ALIAS("DATA_RAM", ram0);
REGION_ALIAS("BSS_RAM", ram0);

__ram0_start__ = ORIGIN(ram0);
__ram0_size__  = LENGTH(ram0);
__ram0_end__   = ORIGIN(ram0) + LENGTH(ram0);
__ram1_start__ = ORIGIN(ram1);
__ram1_size__  = LENGTH(ram1);
__ram1_end__   = ORIGIN(ram1) + LENGTH(ram1);
__ram2_start__ = ORIGIN(ram2);
__ram2_size__  = LENGTH(ram2);
__ram2_end__   = ORIGIN(ram2) + LENGTH(ram2);
__ram3_start__ = ORIGIN(ram3);
__ram3_size__  = LENGTH(ram3);
__ram3_end__   = ORIGIN(ram3) + LENGTH(ram3);
__ram4_start__ = ORIGIN(ram4);
__ram4_size__  = LENGTH(ram4);
__ram4_end__   = ORIGIN(ram4) + LENGTH(ram4);
__ram5_start__ = ORIGIN(ram5);
__ram5_size__  = LENGTH(ram5);
__ram5_end__   = ORIGIN(ram5) + LENGTH(ram5);
__ram6_start__ = ORIGIN(ram6);
__ram6_size__  = LENGTH(ram6);
__ram6_end__   = ORIGIN(ram6) + LENGTH(ram6);
__ram7_start__ = ORIGIN(ram7);
__ram7_size__  = LENGTH(ram7);
__ram7_end__   = ORIGIN(ram7) + LENGTH(ram7);

__flash_vector_start__     = ORIGIN(flash_vectors);
__flash_eeprom_a_start__   = ORIGIN(eeprom_a);
__flash_eeprom_b_start__   = ORIGIN(eeprom_b);
__flash_app_start__        = ORIGIN(flash_fast);
__flash_crc_start__        = ORIGIN(crcinfo);
__flash_new_app_start__    = 0x08080000;
__flash_qml_start__        = 0x080A0000;
__flash_lisp_start__       = 0x080C0000;
__flash_bootloader_start__ = 0x080E0000;

ENTRY(Reset_Handler)

SECTIONS
{
    . = 0;
    _text = .;

    startup : ALIGN(16) SUBALIGN(16)
    {
        KEEP(*(.vectors))
    } > flash_vectors

    /* Flash-write/configuration code must remain outside the EEPROM holes. */
    .text2 : ALIGN(16) SUBALIGN(16)
    {
        *(.text2)
        *(.text2.*)
    } > flash_vectors

    /* Explicit zero-wait region for the real-time control chain. */
    .text_fast : ALIGN(16) SUBALIGN(16)
    {
        /* First-stage deterministic placement. These are the already-ported
         * portions of the active single-motor FOC control chain. Function-
         * level placement can be refined later from DWT timing data. */
        *mcpwm_foc.o(.text .text.* .rodata .rodata.*)
        *mc_interface.o(.text .text.* .rodata .rodata.*)
        *foc_math.o(.text .text.* .rodata .rodata.*)
        *encoder.o(.text .text.* .rodata .rodata.*)
        *digital_filter.o(.text .text.* .rodata .rodata.*)

        /* LispBM is part of the normal firmware image. Keep its largest
         * immutable code blocks below 0x08040000 so the VESC-compatible
         * OTA/data partitions in bank 2 remain untouched. */
        *eval_cps.o(.text .text.* .rodata .rodata.*)
        *fundamental.o(.text .text.* .rodata .rodata.*)
        *lispif_vesc_extensions.o(.text .text.* .rodata .rodata.*)
        *lispif_c_lib.o(.text .text.* .rodata .rodata.*)
        *heap.o(.text .text.* .rodata .rodata.*)
        *lbm_image.o(.text .text.* .rodata .rodata.*)
        *array_extensions.o(.text .text.* .rodata .rodata.*)
        *string_extensions.o(.text .text.* .rodata .rodata.*)
        *math_extensions.o(.text .text.* .rodata .rodata.*)
        *(.text_fast)
        *(.text_fast.*)
    } > flash_fast

    constructors : ALIGN(4) SUBALIGN(4)
    {
        PROVIDE(__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE(__init_array_end = .);
    } > flash_main

    destructors : ALIGN(4) SUBALIGN(4)
    {
        PROVIDE(__fini_array_start = .);
        KEEP(*(.fini_array))
        KEEP(*(SORT(.fini_array.*)))
        PROVIDE(__fini_array_end = .);
    } > flash_main

    .text : ALIGN(16) SUBALIGN(16)
    {
        *(.text)
        *(.text.*)
        *(.rodata)
        *(.rodata.*)
        *(.glue_7t)
        *(.glue_7)
        *(.gcc*)
    } > flash_main

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } > flash_main

    .ARM.exidx :
    {
        PROVIDE(__exidx_start = .);
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
        PROVIDE(__exidx_end = .);
    } > flash_main

    .eh_frame_hdr : { *(.eh_frame_hdr) } > flash_main
    .eh_frame : ONLY_IF_RO { *(.eh_frame) } > flash_main
    .textalign : ONLY_IF_RO { . = ALIGN(8); } > flash_main

    . = ALIGN(4);
    _etext = .;
    _textdata = _etext;

    .crcinfo ORIGIN(crcinfo) :
    {
        KEEP(*(.crcinfo))
    } > crcinfo

    .mstack :
    {
        . = ALIGN(8);
        __main_stack_base__ = .;
        . += __main_stack_size__;
        . = ALIGN(8);
        __main_stack_end__ = .;
    } > MAIN_STACK_RAM

    .pstack :
    {
        __process_stack_base__ = .;
        __main_thread_stack_base__ = .;
        . += __process_stack_size__;
        . = ALIGN(8);
        __process_stack_end__ = .;
        __main_thread_stack_end__ = .;
    } > PROCESS_STACK_RAM

    .data : ALIGN(4)
    {
        . = ALIGN(4);
        PROVIDE(_data = .);
        *(.data)
        *(.data.*)
        *(.ramtext)
        . = ALIGN(4);
        PROVIDE(_edata = .);
    } > DATA_RAM AT > flash_main

    .bss : ALIGN(4)
    {
        . = ALIGN(4);
        PROVIDE(_bss_start = .);
        *(.bss)
        *(.bss.*)
        *(COMMON)
        . = ALIGN(4);
        PROVIDE(_bss_end = .);
        PROVIDE(end = .);
    } > BSS_RAM

    .ram0 (NOLOAD) : ALIGN(4)
    {
        *(.ram0)
        *(.ram0.*)
        . = ALIGN(4);
        __ram0_free__ = .;
    } > ram0

    .ram1 (NOLOAD) : ALIGN(4) { *(.ram1) *(.ram1.*) __ram1_free__ = .; } > ram1
    .ram2 (NOLOAD) : ALIGN(4) { *(.ram2) *(.ram2.*) __ram2_free__ = .; } > ram2
    .ram3 (NOLOAD) : ALIGN(4) { *(.ram3) *(.ram3.*) __ram3_free__ = .; } > ram3

    .ram4 (NOLOAD) : ALIGN(4)
    {
        *(.ram4)
        *(.ram4.*)
        . = ALIGN(4);
        __ram4_free__ = .;
    } > ram4

    .libif (NOLOAD) : ALIGN(4)
    {
        KEEP(*(.libif))
        KEEP(*(.libif.*))
    } > libif

    .ram5 (NOLOAD) : ALIGN(4) { *(.ram5) *(.ram5.*) __ram5_free__ = .; } > ram5
    .ram6 (NOLOAD) : ALIGN(4) { *(.ram6) *(.ram6.*) __ram6_free__ = .; } > ram6
    .ram7 (NOLOAD) : ALIGN(4) { *(.ram7) *(.ram7.*) __ram7_free__ = .; } > ram7
}

__heap_base__ = __ram0_free__;
__heap_end__  = __ram0_end__;

ASSERT(SIZEOF(startup) + SIZEOF(.text2) <= LENGTH(flash_vectors),
       "vector/.text2 exceeds the 16 KiB pre-EEPROM region")
ASSERT(SIZEOF(.text_fast) <= LENGTH(flash_fast),
       ".text_fast exceeds the remaining 256 KiB zero-wait region")
ASSERT(__ram4_free__ <= ORIGIN(libif),
       ".ram4 overlaps the fixed 2 KiB .libif region")
ASSERT(__flash_new_app_start__ == 0x08080000,
       "OTA staging base must match the AT32 application contract")
ASSERT(__flash_bootloader_start__ == 0x080E0000,
       "bootloader base must match the AT32 application contract")
ASSERT(ORIGIN(crcinfo) == 0x0807FFF0,
       "application CRC metadata must remain below the OTA staging region")
