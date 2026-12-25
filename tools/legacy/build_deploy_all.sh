#!/bin/zsh
ROOT=${0:A:h:h:h}
: ${TRACKER_SERIALS:?Set TRACKER_SERIALS to space-separated serials}
trackers=(${=TRACKER_SERIALS})
# Build both roles and deploy: receiver -> board 4 (jtag), tracker -> the three tracker boards (CDC magic).
# usage: build_deploy_all.sh [rx] [trk]   (default both)
export PATH=$ROOT/toolchain/riscv64-unknown-elf-gthread/bin:$PATH BL_SDK_BASE=$ROOT/bouffalo_sdk
P=$ROOT/firmware; S=$ROOT/tools/legacy
want=${*:-rx trk}
if [[ $want == *rx* ]]; then
  cd $P/receiver && gmake CHIP=bl702 BOARD=bl702dk -j8 > build.log 2>&1 || { echo "RX BUILD FAILED"; grep -E "error|undefined" build.log | head -20; exit 1; }
fi
if [[ $want == *trk* ]]; then
  cd $P/tracker && gmake CHIP=bl702 BOARD=bl702dk -j8 > build.log 2>&1 || { echo "TRK BUILD FAILED"; grep -E "error|undefined" build.log | head -20; exit 1; }
fi
if [[ $want == *rx* ]]; then
  cd $P/receiver && zsh $S/deploy_app.sh ${RX_SERIAL:?Set RX_SERIAL} $PWD/flash_app_only.ini jtag 2>&1 | tail -2
fi
if [[ $want == *trk* ]]; then
  cd $P/tracker
  for s in "${trackers[@]}"; do zsh $S/deploy_app.sh $s $PWD/flash_app_only.ini 2>&1 | tail -2; done
fi
