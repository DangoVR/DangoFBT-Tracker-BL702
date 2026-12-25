#!/bin/zsh
ROOT=${0:A:h:h:h}
: ${TRACKER_SERIALS:?Set TRACKER_SERIALS to space-separated serials}
trackers=(${=TRACKER_SERIALS})
# Flash the tracker app onto trackers whose app does not enumerate: waits (up to $1 s, default 600) for each
# board's boot2 IAP port to appear after a physical reset, then updates it.
S=$ROOT/tools/legacy; INI=$ROOT/firmware/tracker/flash_app_only.ini
end=$(( $(date +%s) + ${1:-600} ))
typeset -A done
while (( $(date +%s) < end )); do
  for s in "${trackers[@]}"; do
    [[ -n ${done[$s]} ]] && continue
    if [[ -e /dev/cu.usbmodemB${s}1 ]]; then
      zsh $S/deploy_app.sh $s $INI 2>&1 | tail -1
      [[ -e /dev/cu.usbmodem${s}1 ]] && done[$s]=1
    fi
  done
  (( ${#done} == ${#trackers} )) && { echo "all trackers updated"; exit 0; }
  sleep 0.3
done
echo "timeout; updated: ${(k)done}"; exit 1
