# Software power-on reset of the BL702 via GLB_SWRST_CFG2 (same bits as GLB_SW_POR_Reset).
init
halt 500
set v [read_memory 0x40000018 32 1]
write_memory 0x40000018 32 [expr {$v & ~7}]
catch {write_memory 0x40000018 32 [expr {($v & ~7) | 7}]}
shutdown
