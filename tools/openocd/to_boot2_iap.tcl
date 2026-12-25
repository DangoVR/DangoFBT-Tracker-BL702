# Request boot2 USB IAP (HBN_RSV0 = "USB") and power-on reset, whatever the app is doing.
# Usage: openocd -s . -f bl702.cfg -f to_boot2_iap.tcl
init
halt 500
write_memory 0x4000F100 32 0x00425355
set v [read_memory 0x40000018 32 1]
write_memory 0x40000018 32 [expr {$v & ~7}]
catch {write_memory 0x40000018 32 [expr {($v & ~7) | 7}]}
shutdown
