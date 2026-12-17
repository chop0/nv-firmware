MEMORY {
    FLASH : ORIGIN = 0x10000000, LENGTH = 16M
    RAM   : ORIGIN = 0x20000000, LENGTH = 512K
}

SECTIONS {
    .start_block : ALIGN(4) {
        KEEP(*(.start_block))
    } > FLASH

    /* VTOR requires the table to be aligned to its size rounded up to a power of two. */
    .ram_vectors (NOLOAD) : ALIGN(512) {
        __ram_vectors = .;
        . += SIZEOF(.vector_table);
    } > RAM

    .ram_image : ALIGN(4) {
        __ram_image_start = .;
        *(.text .text.*)
        *(.HardFaultTrampoline .HardFault.*)
        *(.rodata .rodata.*)
        . = ALIGN(4);
        __ram_image_end = .;
    } > RAM AT> FLASH
} INSERT BEFORE .text;

__ram_image_load = LOADADDR(.ram_image);
__vector_table_end = ADDR(.vector_table) + SIZEOF(.vector_table);
/* cortex-m-rt's .text now contains only the flash-resident reset and copy code. */
_stext = ALIGN(LOADADDR(.ram_image) + SIZEOF(.ram_image), ALIGNOF(.text));

ASSERT(SIZEOF(.vector_table) <= 512, "RP2350 vector table exceeds its alignment");
