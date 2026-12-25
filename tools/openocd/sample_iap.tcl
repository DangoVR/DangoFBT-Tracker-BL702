# Sample boot2 state (PC, ra, trap CSRs, USB flags) every ~10 ms until JTAG is lost.
# Flag addresses from firmware/boot2/build/build_out/boot2_isp_bl702.elf (rebuild => update).
init
adapter speed 4000
set last ""
for {set i 0} {$i < 1500} {incr i} {
    if {[catch {halt 100} e]} { echo "[clock milliseconds] halt failed: $e"; break }
    if {[catch {
        set pc [lindex [reg pc] end]
        set ra [lindex [reg ra] end]
        set mc [lindex [reg mcause] end]
        set mepc [lindex [reg mepc] end]
        set f [read_memory 0x4202cfd8 8 2]
        set len [read_memory 0x4202cfdc 32 1]
        set idx [read_memory 0x4202cfe8 32 1]
        set mark [format 0x%08x [read_memory 0x4000F10C 32 1]]
    } e]} { echo "[clock milliseconds] read failed: $e"; break }
    set line "pc=$pc ra=$ra mcause=$mc mepc=$mepc hs/rxb=$f len=$len idx=$idx mark=$mark"
    if {$line ne $last} { echo "[clock milliseconds] $line"; set last $line }
    resume
    sleep 10
}
catch {resume}
shutdown
