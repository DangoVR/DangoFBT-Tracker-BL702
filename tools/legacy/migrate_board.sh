#!/bin/zsh
ROOT=${0:A:h:h:h}
# Move a board from an old boot2 + m0probe to the current boot2 + m0probe, no strap needed:
#   m0probe 'b' -> old boot2 IAP -> usbtest updater (1-packet writes) -> new boot2 (via updater,
#   readback-verified) -> updater 0x21 -> new boot2 IAP -> stock BLFlashCommand app update.
# usage: migrate_board.sh SERIAL12
SER=$1
S=$ROOT/tools/legacy
APP=/dev/cu.usbmodem${SER}1
B2=/dev/cu.usbmodemB${SER}1
UPD=/dev/cu.usbmodemT${SER}1
UPD_BIN=$ROOT/firmware/examples/usbtest/build/build_out/usbtest_bl702.bin
set -e
if [[ ! -e $UPD ]]; then
  uv run --with pyserial python -I $ROOT/tools/app_to_iap.py $APP
  for i in $(seq 1 20); do [[ -e $B2 ]] && break; sleep 0.3; done
  for i in $(seq 1 12); do
    out=$(uv run --with pyserial python -u -I $S/b2flash.py $B2 --write 0x10000 $UPD_BIN chunk=52 retry nohash --reset 2>&1) || true
    echo "$out" | grep -q "handshake failed\|could not open" || break
    sleep 0.3
  done
  echo "$out" | grep -E "erased|wrote|sha256|reset"
  echo "$out" | grep -q "sha256 readback MATCH" || { echo "updater install failed"; exit 1; }
  for i in $(seq 1 40); do [[ -e $UPD ]] && break; sleep 1; done
fi
echo "== boot2 update"
zsh $S/boot2_update.sh $UPD
for i in $(seq 1 40); do [[ -e $UPD ]] && break; sleep 1; done
echo "== app update with the stock tool"
for i in $(seq 1 40); do
  out=$(uv run --with pyserial python -I $S/usbtest_to_iap.py $UPD 2>&1) || true
  echo "$out" | grep -q "reset b'OK'" && break
  sleep 0.5
done
zsh $S/tool_app_update.sh $B2
for i in $(seq 1 40); do [[ -e $APP ]] && { echo "app up after ${i}s"; break; }; sleep 1; done
timeout 6 uv run --with pyserial python -I $ROOT/tools/cdc_read.py $APP 2 2>&1 | tail -1
