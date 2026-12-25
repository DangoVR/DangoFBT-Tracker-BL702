proc dtmcs {w} { irscan bl702.cpu 0x10; return [drscan bl702.cpu 32 $w] }
proc dmi {op addr data wait} {
    irscan bl702.cpu 0x11
    drscan bl702.cpu 41 [format 0x%x [expr {($addr << 34) | ($data << 2) | $op}]]
    runtest $wait
    set r [drscan bl702.cpu 41 0]
    runtest $wait
    return $r
}
init
foreach a {0x38 0x16 0x12 0x40 0x04 0x11} {
    dtmcs 0x30000
    dmi 2 0x10 1 50
    echo "reg $a -> [dmi 1 $a 0 500]  dtmcs [dtmcs 0]"
}
shutdown
