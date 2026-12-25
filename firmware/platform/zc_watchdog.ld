/* Included inside the board SECTIONS, just before .noinit_data. */
.zc_wd_record (NOLOAD) : ALIGN(4) {
    KEEP(*(.noinit_data.zc_wd_record))
} > ram_memory
ASSERT(SIZEOF(.zc_wd_record) == 64, "wrong watchdog record size")
