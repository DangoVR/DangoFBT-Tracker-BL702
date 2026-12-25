#!/bin/zsh
ROOT=${0:A:h:h:h}
# Update boot2 on a board running the usbtest updater app (no ROM strap needed):
# write boot2 at 0x0 with readback verify, then power-on reset into it.
# usage: boot2_update.sh UPDATER_PORT [BOOT2_BIN]
PORT=$1
BIN=${2:-$ROOT/firmware/boot2/build/build_out/boot2_isp_bl702.bin}
S=$ROOT/tools/legacy
for i in $(seq 1 60); do [[ -e $PORT ]] && break; sleep 1; done
for i in $(seq 1 40); do
  out=$(uv run --with pyserial python -u -I $S/b2flash.py $PORT --write 0x0 $BIN chunk=2048 --allow-boot2 nohash readverify 2>&1)
  echo "$out" | grep -q "handshake failed\|could not open" || break
  sleep 0.5
done
echo "$out" | grep -v "^  cmd"
echo "$out" | grep -q "readback MATCH" || { echo "boot2 NOT verified; not resetting"; exit 1; }
for i in $(seq 1 40); do
  out=$(uv run --with pyserial python -u -I $S/b2flash.py $PORT --por 2>&1)
  echo "$out" | grep -q "handshake failed" || break
  sleep 0.5
done
echo "$out" | tail -1
