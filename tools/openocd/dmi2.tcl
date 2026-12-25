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
dtmcs 0x10000
echo "dmctl w   [dmi 2 0x10 1 50]"
foreach w {50 2000 100000} {
    dtmcs 0x10000
    echo "dmstat w=$w [dmi 1 0x11 0 $w]  dtmcs [dtmcs 0]"
}
dtmcs 0x10000
echo "haltreq   [dmi 2 0x10 0x80000001 2000]"
dtmcs 0x10000
echo "dmctl r   [dmi 1 0x10 0 2000] dtmcs [dtmcs 0]"
dtmcs 0x10000
echo "dmstat    [dmi 1 0x11 0 100000] dtmcs [dtmcs 0]"
dtmcs 0x10000
dmi 2 0x10 0x1 2000
shutdown
