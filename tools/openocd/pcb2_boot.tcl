# Attach to a running PCB2 without reset. Sample before changing any boot flags.
# openocd -s openocd -f bl702.cfg -f pcb2_boot.tcl
init
set was_running [expr {[$_TARGETNAME curstate] eq "running"}]
halt 500
set failed [catch {
    foreach r {pc ra sp mcause mepc mtval} { echo [reg $r] }
    foreach {name addr} {
        BOOT_REQUEST 0x4000f100
        BOOT_STAGE   0x4000f10c
        ROOT_CLOCK   0x4000f030
        DCDC18_TOP_0 0x4000f814
        RF_TOP_AON   0x4000f880
        XTAL_STATUS  0x4000f888
        GPIO_INPUT   0x40000180
        GPIO_LATCH   0x40000188
        GPIO_ENABLE  0x40000190
        USB_FRAME    0x4000d818
        USB_ERROR    0x4000d81c
    } {
        set value [read_memory $addr 32 1]
        echo [format "%-14s %s = 0x%08x" $name $addr $value]
        if {$name eq "BOOT_STAGE"} { set stage $value }
    }
    if {$stage == 0xa3000010} {
        # Addresses from the linked libbl702_rf kcal_core polling loop.
        foreach addr {0x40001244 0x40001248} {
            echo [format "RF calibration %s = 0x%08x" $addr [read_memory $addr 32 1]]
        }
    }
} reason]
if {$was_running} { resume }
if {$failed} { error $reason }
shutdown
