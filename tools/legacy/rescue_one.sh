#!/bin/zsh
ROOT=${0:A:h:h:h}
# Wait (up to $2 s) for one board's boot2 IAP port, then flash INI ($3) through it.
# usage: rescue_one.sh SERIAL12 SECS INI
S=$ROOT/tools/legacy; end=$(( $(date +%s) + $2 ))
while (( $(date +%s) < end )); do
  if [[ -e /dev/cu.usbmodemB${1}1 ]]; then zsh $S/deploy_app.sh $1 $3 2>&1 | tail -1; [[ -e /dev/cu.usbmodem${1}1 ]] && exit 0; fi
  sleep 0.3
done
echo "$1: timeout"; exit 1
