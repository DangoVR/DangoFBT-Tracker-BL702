proc dmi {op addr data} {
    irscan bl702.cpu 0x11
    set v [expr {($addr << 34) | ($data << 2) | $op}]
    drscan bl702.cpu 41 [format 0x%x $v]
    runtest 50
    set r [drscan bl702.cpu 41 0]
    runtest 50
    return $r
}
proc dtmcs {w} { irscan bl702.cpu 0x10; return [drscan bl702.cpu 32 $w] }
init
echo "idcode  [irscan bl702.cpu 0x01; drscan bl702.cpu 32 0]"
echo "dtmcs   [dtmcs 0]"
echo "hardrst [dtmcs 0x30000]"
echo "dmctl w [dmi 2 0x10 1]"
echo "dmctl r [dmi 1 0x10 0]"
echo "dmstat  [dmi 1 0x11 0]"
echo "hartinf [dmi 1 0x12 0]"
echo "abstcs  [dmi 1 0x16 0]"
echo "dtmcs   [dtmcs 0]"
shutdown
