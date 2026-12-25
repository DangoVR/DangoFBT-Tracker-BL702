#!/bin/zsh
ROOT=${0:A:h:h:h}
# Wait for boards to show up in boot2 USB IAP (button held at power-up) and flash INI to each.
# Boards are flashed in parallel the moment their IAP port appears (boot2 only waits ~20 s).
# usage: recover_wait.sh INI SERIAL12...   (polls RECOVER_SECS, default 15 min)
INI=$1; shift
S=$ROOT/tools/legacy
typeset -A started
end=$(( $(date +%s) + ${RECOVER_SECS:-900} ))
flash() {
  local s=$1
  if zsh $S/tool_app_update.sh /dev/cu.usbmodemB${s}1 $INI > /tmp/recover_$s.log 2>&1; then
    echo "$s: flashed OK"; touch /tmp/recover_$s.ok
  else
    echo "$s: flash FAILED (see /tmp/recover_$s.log); re-enter IAP to retry"; rm -f /tmp/recover_$s.busy
  fi
}
for s in $@; do rm -f /tmp/recover_$s.ok /tmp/recover_$s.busy; done
while (( $(date +%s) < end )); do
  left=0
  for s in $@; do
    [[ -e /tmp/recover_$s.ok ]] && continue
    left=1
    if [[ ! -e /tmp/recover_$s.busy && -e /dev/cu.usbmodemB${s}1 ]]; then
      echo "$s: in IAP, flashing"; touch /tmp/recover_$s.busy
      flash $s &
    fi
  done
  (( left == 0 )) && { wait; echo "all recovered"; exit 0; }
  sleep 0.3
done
wait
echo "timeout"; exit 1
