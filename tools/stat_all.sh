#!/bin/zsh
# stat_all.sh SECS OUTDIR [MAX_LINES]
set -e
zsh "${0:A:h}/cap_all.sh" "$1" "$2-run"
zsh "${0:A:h}/cap_all.sh" 4 "$2" ZCSTACKS ZCSTACKS
for log in "$2"/{rx,t*}.log; do
  echo "== ${log:t}"
  grep -aE 'esb |conn |TPS|esb_write' "$log" | cut -c1-250 | head -n "${3:-9}"
done
