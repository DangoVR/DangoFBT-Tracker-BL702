#!/bin/sh
# Native tests only. No USB devices or cross toolchain needed.
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
tc="${BL_SDK_BASE:-$PWD/bouffalo_sdk}/components/wireless/bluetooth/blestack/src/common/tinycrypt"
run_c() {
    echo "Testing $1"
    cc -std=c11 -O2 -Ifirmware/platform/include "$@" -lm -o "$tmp/test"
    "$tmp/test"
}
for name in device_address duration vqf_mul listener link prx_watch radio_slot uf2_tap button_off watchdog; do
    run_c "firmware/tests/${name}_test.c"
done
run_c firmware/tests/watchdog_test.c -DZC_WD_TRACKER
run_c firmware/boot2/tests/uf2_test.c -Ifirmware/boot2 firmware/boot2/uf2.c
sh firmware/tests/pcb2_fem_test.sh
# These tests provide host replacements for the RTOS primitives.
mkdir -p "$tmp/zephyr/sys" "$tmp/system" "$tmp/sensor"
for header in globals.h sensor/sensor.h system/system.h system/watchdog.h util.h zephyr/kernel.h zephyr/spinlock.h zephyr/sys/atomic.h; do
    : > "$tmp/$header"
done
tracker=firmware/fork/tracker/src
run_c firmware/tests/cal_pose_test.c -I"$tmp" -I"$tracker"
run_c firmware/tests/lsm6dsv_test.c -Ifirmware/platform/include/tracker -Ifirmware/zcompat/include -I"$tracker"
run_c firmware/tests/hid_test.c -Ifirmware/zcompat/include -Ifirmware/platform/include/receiver
python3 firmware/tests/rx_stats_test.py
python3 firmware/tests/tracker_paths_test.py
run_c firmware/tests/pose_slot_test.c -I"$tmp" "$tracker/util.c"
run_c firmware/tests/motion_state_test.c -I"$tracker" -I"$tmp" "$tracker/sensor/motion_state.c" "$tracker/util.c"
run_c firmware/tests/power_request_test.c -I"$tmp" -DZC_BOARD_BL702S
run_c firmware/tests/power_request_test.c -I"$tmp"
run_c firmware/tests/receiver_status_test.c -I"$tmp"
for mag in 0 1; do
    run_c firmware/tests/cal_sample_test.c -I"$tmp" -DCONFIG_SENSOR_USE_MAGNETOMETER="$mag"
done
python3 firmware/tests/mag_replay.py
python3 firmware/tests/listener_summary_test.py
python3 firmware/tests/vqf_replay.py --self-test
vqf=firmware/fork/tracker/vqf-c/src
run_c firmware/tests/vqf_rotation_test.c -I"$vqf" -Ifirmware/fork/tracker/src/sensor/fusion/vqf \
    -ffp-contract=off -fno-fast-math -DVQF_EXACT_LP -DVQF_EXACT_INV -DVQF_EXACT_MEAN \
    -DVQF_OUTPUT_OBSERVER -DVQF_OUTPUT_TAU_ACC=3.264f "$vqf/vqf.c"
run_c firmware/tests/ota_begin_test.c -DOTA_RAM=0
run_c firmware/tests/ota_begin_test.c -I"$tc/include" "$tc/source/sha256.c" "$tc/source/utils.c"
python3 firmware/tests/attached_console_test.py
python3 firmware/ram_update/test_flash_model.py --tinycrypt "$tc"
