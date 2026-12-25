INCLUDE "memmap_default.incl"
ASSERT(__flash_binary_end <= 0x101ff000, "Firmware overlaps the TP1 calibration sector")
