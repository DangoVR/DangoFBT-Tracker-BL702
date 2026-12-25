#!/bin/zsh
ROOT=${0:A:h:h:h}
# Stock BLFlashCommand app-only update through boot2 USB IAP.
# usage: tool_app_update.sh BOOT2_PORT [INI]
# The board must already be in boot2's IAP window (app 'b' command / usbtest 0x21 / power-up).
PORT=$1
INI=${2:-$ROOT/firmware/examples/m0probe/flash_app_only.ini}
TOOL=$ROOT/bouffalo_sdk/tools/bflb_tools/bouffalo_flash_cube/BLFlashCommand-macos
LOG=/tmp/tool_app_update_$(date +%H%M%S).log
for i in $(seq 1 20); do [[ -e $PORT ]] && break; sleep 0.5; done
$TOOL --interface=uart --port=$PORT --chipname=bl702 --baudrate=2000000 --config=$INI > $LOG 2>&1
grep -E "Handshake succeeded|eflash loader found|Flash load handshake|mac addr|Start to write|Erase time|Flash load time|SHA caled|Verification|ErrorCode|programming" $LOG | cut -c30- | head -30
echo "log: $LOG"
grep -q "All programming completed successfully" $LOG
