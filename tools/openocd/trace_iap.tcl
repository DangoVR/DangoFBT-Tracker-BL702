# Trace boot2's USB IAP: break on usb_recv (loader running) and mediaboot_main (left IAP).
# Addresses from firmware/boot2/build/build_out/boot2_isp_bl702.elf (rebuild => update).
set RECV      0x220154ca
set MEDIABOOT 0x230044e4
proc flags {} {
    set hs  [read_memory 0x4202cfd8 8 1]
    set rxb [read_memory 0x4202cfd9 8 1]
    set txb [read_memory 0x4202cfda 8 1]
    set rdy [read_memory 0x4202d028 8 1]
    set len [read_memory 0x4202cfdc 32 1]
    return "handshake=$hs ready=$rdy rx_busy=$rxb tx_busy=$txb rx_len=$len"
}
init
halt 500
echo "start: [reg pc] MARK=[format 0x%08x [read_memory 0x4000F10C 32 1]] [flags]"
bp $RECV 2 hw
bp $MEDIABOOT 2 hw
resume
for {set i 0} {$i < 6} {incr i} {
    if {[catch {wait_halt 15000}]} { echo "no halt within 15 s"; break }
    set pc [lindex [reg pc] end]
    echo "hit $i: pc=$pc ra=[lindex [reg ra] end] a0=[lindex [reg a0] end] a1=[lindex [reg a1] end] a2=[lindex [reg a2] end] [flags]"
    if {$pc == $MEDIABOOT} { break }
    resume
}
rbp all
resume
shutdown
