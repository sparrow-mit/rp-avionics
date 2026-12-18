ENTRY(Reset_Handler)

/* Official RP2350 memory map (matches pico-sdk rp2350/memmap_default.ld):
 * 512 KB striped main SRAM + 4 KB SCRATCH_X (SRAM8) + 4 KB SCRATCH_Y (SRAM9). */
MEMORY
{
    FLASH     (rx)  : ORIGIN = 0x10000000, LENGTH = 4096K
    RAM       (rwx) : ORIGIN = 0x20000000, LENGTH = 512K
    SCRATCH_X (rwx) : ORIGIN = 0x20080000, LENGTH = 4K
    SCRATCH_Y (rwx) : ORIGIN = 0x20081000, LENGTH = 4K
}

SECTIONS
{
    .vectors : ALIGN(512) { KEEP(*(.vectors)) } > FLASH
    ASSERT(SIZEOF(.vectors) == 68 * 4, "RP2350 vector table must contain 68 words (16 system + 52 IRQs)")

    .image_def : ALIGN(4) { KEEP(*(.image_def)) } > FLASH
    ASSERT(ADDR(.image_def) + SIZEOF(.image_def) <= 0x10001000, "image_def must be in the first 4 KB")

    .text : ALIGN(4)
    {
        *(.text .text.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
    } > FLASH

    .data : ALIGN(4)
    {
        __data_start__ = .;
        *(.data .data.*)
        . = ALIGN(4);
        __data_end__ = .;
    } > RAM AT > FLASH
    __data_load__ = LOADADDR(.data);

    .bss (NOLOAD) : ALIGN(4)
    {
        __bss_start__ = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end__ = .;
    } > RAM

    __stack_top = ORIGIN(RAM) + LENGTH(RAM);

    /DISCARD/ : { *(.ARM.exidx*) *(.ARM.extab*) *(.comment) }
}
