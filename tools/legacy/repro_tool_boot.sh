#!/bin/zsh
ROOT=${0:A:h:h:h}
# Repeat: m0probe 'b' -> boot2 IAP -> stock tool app update -> wait for m0probe; stop on failure.
# usage: repro_tool_boot.sh SERIAL12 N
SER=$1; N=${2:-5}
S=$ROOT/tools/legacy
APP=/dev/cu.usbmodem${SER}1
B2=/dev/cu.usbmodemB${SER}1
for n in $(seq 1 $N); do
  uv run --with pyserial python -I $ROOT/tools/app_to_iap.py $APP
  zsh $S/tool_app_update.sh $B2 > /tmp/repro_tool_$n.log 2>&1 || { echo "run $n: tool failed"; tail -5 /tmp/repro_tool_$n.log; exit 2; }
  up=0
  for i in $(seq 1 45); do [[ -e $APP ]] && { up=$i; break; }; sleep 1; done
  if (( up == 0 )); then echo "run $n: APP DID NOT COME UP"; exit 1; fi
  echo "run $n: app up after ${up}s"
  sleep 2
done
