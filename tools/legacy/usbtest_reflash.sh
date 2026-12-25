#!/bin/zsh
ROOT=${0:A:h:h:h}
# Rebuild-free reflash of usbtest on board 4: app -> boot2 IAP -> b2flash (1-packet chunks) -> reset,
# then wait for the usbtest port. usage: usbtest_reflash.sh [IMAGE]
IMG=${1:-$ROOT/firmware/examples/usbtest/build/build_out/usbtest_bl702.bin}
S=$ROOT/tools/legacy
APP=/dev/cu.usbmodemT${RX_SERIAL:?Set RX_SERIAL}1
B2=/dev/cu.usbmodemB${RX_SERIAL}1
if [[ -e $APP ]]; then uv run --with pyserial python -I $S/usbtest_to_iap.py $APP; fi
for i in $(seq 1 30); do [[ -e $B2 ]] && break; sleep 0.5; done
for i in $(seq 1 30); do
  out=$(uv run --with pyserial python -u -I $S/b2flash.py $B2 --write 0x10000 $IMG chunk=52 retry nohash --reset 2>&1)
  echo "$out" | grep -q "handshake failed\|could not open\|No such file" || break
  sleep 0.5
done
echo "$out" | grep -v "^  cmd"
for i in $(seq 1 60); do [[ -e $APP ]] && { echo "usbtest up after ${i}s"; exit 0; }; sleep 1; done
echo "usbtest port did not appear"; exit 1
