#!/bin/zsh
ROOT=${0:A:h:h:h}
# Run b2flash write test on board 4 and, the moment its output stalls for >0.8 s, halt boot2 over
# JTAG and dump USB EP1(IN)/EP2(OUT) controller state plus loader flags.
PORT=${1:?Pass the bootloader port}
IMG=${2:-$ROOT/firmware/examples/m0probe/build/build_out/m0probe_bl702.bin}
CHUNK=${3:-256}
GDB=$ROOT/toolchain/riscv64-unknown-elf-gthread/bin/riscv64-unknown-elf-gdb
ELF=$ROOT/firmware/boot2/build/build_out/boot2_isp_bl702.elf
LOG=/tmp/b2flash_run.log
cd $ROOT/tools/openocd
openocd -s . -f bl702.cfg -c "init" > /tmp/ocd_srv.log 2>&1 &
OCD=$!
sleep 1.5
uv run --with pyserial python -u -I $ROOT/tools/legacy/b2flash.py $PORT --write 0x10000 $IMG chunk=$CHUNK -v > $LOG 2>&1 &
PY=$!
last=0; still=0
while kill -0 $PY 2>/dev/null; do
  sz=$(stat -f %z $LOG)
  if [[ $sz == $last && $sz -gt 0 ]]; then still=$((still+1)); else still=0; last=$sz; fi
  if (( still >= 8 )) && grep -q "erased" $LOG; then
    echo "== stall detected; dumping"
    $GDB -q -batch $ELF -ex "target extended-remote :3333" -ex "monitor halt" \
      -ex "bt 6" -ex "p usb_handshake_flag" -ex "p usb_acm_ready_flag" -ex "p acm_rx_busy_flag" -ex "p acm_tx_busy_flag" \
      -ex "p g_rx_buf_len" -ex "p g_rx_buf_index" \
      -ex "x/8xb g_eflash_loader_readbuf[0]" -ex "x/8xb g_eflash_loader_readbuf[1]" \
      -ex "p/x g_bl_udc.in_ep[1]" -ex "p/x g_bl_udc.out_ep[2]" -ex "p/x g_eflash_loader_cmd_ack_buf[0]" \
      -ex "x/4wx 0x4000D820" -ex "x/2wx 0x4000D840" -ex "x/wx 0x4000D914" -ex "x/wx 0x4000D924" -ex "x/wx 0x4000D800" \
      -ex "monitor resume" -ex "detach" 2>&1 | grep -E "^\\$|^#|^0x"
    break
  fi
  sleep 0.1
done
wait $PY
cat $LOG
kill $OCD 2>/dev/null
