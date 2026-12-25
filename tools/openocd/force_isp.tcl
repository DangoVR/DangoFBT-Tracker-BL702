# Reset the BL702, catch the ROM at its boot-mode decision and force
# "boot from interface" (ROM ISP over USB/UART), independent of the GPIO28 strap.
# ROM addresses are from the BL702 mask-ROM dump (rom/bl702_rom.bin):
#   0x21000a42: jal boot_pin_read (0x210043a8);  0x21000a46: mv s1,a0  (s1=1 -> Boot from IF)
# Usage: openocd -s . -f bl702.cfg -c "set RSTBITS 2" -f force_isp.tcl
#   RSTBITS: GLB_SWRST_CFG2 bits to pulse (1 = power-on, 2 = CPU, 4 = system). Default 2.
if {![info exists RSTBITS]} { set RSTBITS 2 }
init
adapter speed 1000
halt 500
# dmcontrol: dmactive | setresethaltreq -> hart halts out of its next reset
riscv dmi_write 0x10 0x9
set v [read_memory 0x40000018 32 1]
write_memory 0x40000018 32 [expr {$v & ~7}]
catch {write_memory 0x40000018 32 [expr {($v & ~7) | $RSTBITS}]}
sleep 100
echo "dmstatus after reset: [format 0x%08x [riscv dmi_read 0x11]]"
# ack havereset, clear the reset-halt request
riscv dmi_write 0x10 0x10000005
riscv dmi_write 0x10 0x1
catch {halt 500}
echo "after reset: [reg pc]"
bp 0x21000a46 2 hw
resume
if {[catch {wait_halt 3000}]} {
    catch {halt 500}
    echo "breakpoint not hit, pc=[reg pc]"
} else {
    echo "at decision: [reg pc] [reg a0]"
    reg a0 1
}
rbp all
resume
shutdown
