#!/bin/zsh
ROOT=${0:A:h:h}
# Dump usbtest's USB event trace over JTAG (no breakpoints) and decode it.
# usage: utrace.sh [LAST_N]
ELF=$ROOT/firmware/examples/usbtest/build/build_out/usbtest_bl702.elf
GDB=$ROOT/toolchain/riscv64-unknown-elf-gthread/bin/riscv64-unknown-elf-gdb
cd $ROOT/tools/openocd
openocd -s . -f bl702.cfg -c "init" > /tmp/ocd_srv.log 2>&1 &
OCD=$!
sleep 1.2
$GDB -q -batch $ELF -ex "target extended-remote :3333" -ex "monitor halt" \
  -ex "dump binary memory /tmp/utrace.bin &usb_trace[0] &usb_trace[1024]" \
  -ex "p usb_trace_idx" -ex "p stat_cmds" -ex "p stat_bad" -ex "p stat_timeouts" \
  -ex "p usb_handshake_flag" -ex "p acm_rx_busy_flag" -ex "p g_rx_buf_len" -ex "p g_rx_buf_index" \
  -ex "x/wx 0x4000D844" -ex "x/wx 0x4000D924" \
  -ex "monitor resume" -ex "detach" 2>&1 | grep -E "^\\$|^0x" > /tmp/utrace_vars.txt
kill $OCD 2>/dev/null
cat /tmp/utrace_vars.txt
IDX=$(grep -m1 '^\$1' /tmp/utrace_vars.txt | awk '{print $3}')
python3 $ROOT/tools/utrace_decode.py /tmp/utrace.bin $IDX ${1:-200}
