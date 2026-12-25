#!/bin/zsh
# cap_all.sh SECONDS OUTDIR [SEND_RX] [SEND_TRK]
set -e
: ${RX_SERIAL:?Set RX_SERIAL to the receiver serial}
: ${TRACKER_SERIALS:?Set TRACKER_SERIALS to space-separated serials}
args=("rx=/dev/cu.usbmodem${RX_SERIAL}1:$3")
i=0
for serial in ${=TRACKER_SERIALS}; do
  args+=("t$i=/dev/cu.usbmodem${serial}1:$4")
  i=$((i+1))
done
mkdir -p "$2"
uv run --with pyserial python -I "${0:A:h}/cdc_multi.py" "$1" "$2" "${args[@]}"
