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
dtmcs 0x30000
echo "dmctl act   [dmi 2 0x10 1 50]"
echo "dmctl r     [dmi 1 0x10 0 50]"
echo "halt+ndmrst [dmi 2 0x10 0x80000003 200]"
echo "halt        [dmi 2 0x10 0x80000001 2000]"
echo "dmctl r     [dmi 1 0x10 0 50]  dtmcs [dtmcs 0]"
echo "dmstat      [dmi 1 0x11 0 2000]  dtmcs [dtmcs 0]"
shutdown
