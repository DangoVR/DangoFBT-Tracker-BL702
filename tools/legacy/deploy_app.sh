#!/bin/zsh
ROOT=${0:A:h:h:h}
# App update: app -> boot2 USB IAP -> stock BLFlashCommand -> wait for the app.
# usage: deploy_app.sh SERIAL12 INI [jtag]
#   default: ask the running app (BOUFFALOLAB5555RESET magic / 'b') to reboot into IAP
#   jtag:    force IAP over JTAG (only with the intended adapter connected), for a wedged app
SER=$1; INI=$2; MODE=$3
S=$ROOT/tools/legacy
APP=/dev/cu.usbmodem${SER}1
B2=/dev/cu.usbmodemB${SER}1
wait_b2() { for i in $(seq 1 60); do [[ -e $B2 ]] && return 0; sleep 0.5; done; return 1; }
if [[ ! -e $B2 ]]; then
  if [[ $MODE == jtag ]]; then
    (cd $ROOT/tools/openocd && timeout 20 openocd -s . -f bl702.cfg -f to_boot2_iap.tcl > /tmp/ocd_iap_$SER.log 2>&1)
  elif [[ -e $APP ]]; then
    uv run --with pyserial python -I $ROOT/tools/app_to_iap.py $APP || { echo "$SER: could not reach app"; exit 3; }
  fi
  # boot2's IAP window is 20 s from reset and macOS can take >10 s to enumerate it
  wait_b2 || { echo "$SER: boot2 IAP port did not appear"; exit 3; }
fi
for t in 1 2 3; do
  zsh $S/tool_app_update.sh $B2 $INI > /tmp/deploy_$SER.log 2>&1 && break
  echo "$SER: tool attempt $t failed"; tail -3 /tmp/deploy_$SER.log
  [[ $t == 3 ]] && exit 2
  # a failed attempt usually means boot2's window closed under the tool; a boot-guarded app reopens it
  # within ~60 s (watchdog), so wait for the port to go away and come back
  for i in $(seq 1 20); do [[ -e $B2 ]] || break; sleep 0.5; done
  for i in $(seq 1 180); do [[ -e $B2 ]] && break; sleep 0.5; done
  [[ -e $B2 ]] || { echo "$SER: IAP window gone"; exit 2; }
  sleep 1
done
for i in $(seq 1 45); do [[ -e $APP ]] && { echo "$SER: app up after ${i}s"; exit 0; }; sleep 1; done
echo "$SER: APP DID NOT COME UP"; exit 1
