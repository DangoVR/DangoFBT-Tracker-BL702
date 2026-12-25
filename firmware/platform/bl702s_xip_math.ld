/* Keep room in shared OCRAM for the fork's magnetometer calibration pool.
 * The VQF functions and its hot soft-double multiply/add routines stay in ITCM. */
SECTIONS {
    .xip_math : {
        *libgcc.a:*di3.o(.text .text.*)
        *libgcc.a:divdf3.o(.text .text.*)
    } > xip_memory
} INSERT BEFORE .itcm_region;

INCLUDE bl702_flash_tcm.ld
