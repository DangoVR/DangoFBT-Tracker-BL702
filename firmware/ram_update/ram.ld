OUTPUT_ARCH(riscv)
ENTRY(worker_entry)
SECTIONS {
    .text 0x22014000 : AT(0x42014000) {
        KEEP(*(.entry)) *(.text .text.*)
        . = ALIGN(4);
    }
    /* Different bus aliases, same physical RAM. Keep constants on data bus. */
    .data (LOADADDR(.text) + SIZEOF(.text)) : AT(LOADADDR(.text) + SIZEOF(.text)) {
        *(.rodata .rodata.* .srodata .srodata.*)
        *(.data .data.* .sdata .sdata.* .retention .retention_noinit)
        . = ALIGN(4);
        __flat_end = .;
    }
    ASSERT(__flat_end <= 0x42024000 - 64, "worker exceeds flash region")
    /* RF library uses 0x42024000..0x420243ff. */
    .bss 0x42024400 (NOLOAD) : {
        __bss = .;
        PROVIDE(__global_pointer$ = . + 0x800);
        *(.sbss .sbss.* .bss .bss.* COMMON)
        . = ALIGN(16); __bss_end = .;
    }
    .stack (NOLOAD) : { . += 8192; __sp = .; }
    ASSERT(__sp <= 0x4202f000, "stack overlaps transition area")
    /DISCARD/ : { *(.eh_frame* .comment .note* .debug* .riscv.attributes) }
}
