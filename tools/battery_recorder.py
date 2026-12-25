#!/usr/bin/env python3
"""
DangoFBT-Receiver — Multi-tracker Battery Drainage Recorder (macOS IOKit HID).

Reads 64-byte HID input reports non-exclusively (kIOHIDOptionsTypeNone) from the
DangoFBT-Receiver (VID 0x1209, PID 0x7690) using macOS IOKit via ctypes
(no third-party Python packages required), leaving the CDC console port free.

Outputs per session directory:
  - samples.csv   : long-format time series (one row per tracker per sample)
  - wide_mv.csv   : side-by-side battery voltage (mV) across all trackers
  - wide_pct.csv  : side-by-side battery percentage (%) across all trackers
  - events.log    : attach/detach, tracker online/offline, low-battery milestones
  - summary.txt   : continuously updated side-by-side comparison table
"""

import argparse
import ctypes
import ctypes.util
import csv
import datetime as dt
import os
import signal
import struct
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

DEFAULT_VID = 0x1209
DEFAULT_PID = 0x7690
REPORT_LEN = 64
RECORD_LEN = 16
RECORDS_PER_REPORT = REPORT_LEN // RECORD_LEN

# CoreFoundation & IOKit ctypes bindings
CF = ctypes.CDLL(ctypes.util.find_library("CoreFoundation"))
IOKIT = ctypes.CDLL(ctypes.util.find_library("IOKit"))

c_void_p = ctypes.c_void_p
c_int32 = ctypes.c_int32
c_uint32 = ctypes.c_uint32
c_long = ctypes.c_long
c_double = ctypes.c_double
c_char_p = ctypes.c_char_p
c_uint8_p = ctypes.POINTER(ctypes.c_uint8)

kCFStringEncodingUTF8 = 0x08000100
kCFNumberSInt32Type = 3
kIOHIDOptionsTypeNone = 0

CF.CFStringCreateWithCString.argtypes = [c_void_p, c_char_p, c_uint32]
CF.CFStringCreateWithCString.restype = c_void_p
CF.CFStringGetCString.argtypes = [c_void_p, ctypes.c_char_p, c_long, c_uint32]
CF.CFStringGetCString.restype = ctypes.c_bool
CF.CFNumberCreate.argtypes = [c_void_p, c_long, c_void_p]
CF.CFNumberCreate.restype = c_void_p
CF.CFDictionaryCreateMutable.argtypes = [c_void_p, c_long, c_void_p, c_void_p]
CF.CFDictionaryCreateMutable.restype = c_void_p
CF.CFDictionarySetValue.argtypes = [c_void_p, c_void_p, c_void_p]
CF.CFDictionarySetValue.restype = None
CF.CFRelease.argtypes = [c_void_p]
CF.CFRelease.restype = None
CF.CFRunLoopGetCurrent.argtypes = []
CF.CFRunLoopGetCurrent.restype = c_void_p
CF.CFRunLoopRunInMode.argtypes = [c_void_p, c_double, ctypes.c_bool]
CF.CFRunLoopRunInMode.restype = c_int32
CF.CFRunLoopStop.argtypes = [c_void_p]
CF.CFRunLoopStop.restype = None

kCFRunLoopDefaultMode = c_void_p.in_dll(CF, "kCFRunLoopDefaultMode")
kCFTypeDictionaryKeyCallBacks = c_void_p.in_dll(CF, "kCFTypeDictionaryKeyCallBacks")
kCFTypeDictionaryValueCallBacks = c_void_p.in_dll(CF, "kCFTypeDictionaryValueCallBacks")

IOHIDDeviceCallback = ctypes.CFUNCTYPE(None, c_void_p, c_int32, c_void_p, c_void_p)
IOHIDReportCallback = ctypes.CFUNCTYPE(
    None, c_void_p, c_int32, c_void_p, c_int32, c_uint32, c_uint8_p, c_long
)

IOKIT.IOHIDManagerCreate.argtypes = [c_void_p, c_uint32]
IOKIT.IOHIDManagerCreate.restype = c_void_p
IOKIT.IOHIDManagerSetDeviceMatching.argtypes = [c_void_p, c_void_p]
IOKIT.IOHIDManagerSetDeviceMatching.restype = None
IOKIT.IOHIDManagerRegisterDeviceMatchingCallback.argtypes = [c_void_p, IOHIDDeviceCallback, c_void_p]
IOKIT.IOHIDManagerRegisterDeviceMatchingCallback.restype = None
IOKIT.IOHIDManagerRegisterDeviceRemovalCallback.argtypes = [c_void_p, IOHIDDeviceCallback, c_void_p]
IOKIT.IOHIDManagerRegisterDeviceRemovalCallback.restype = None
IOKIT.IOHIDManagerScheduleWithRunLoop.argtypes = [c_void_p, c_void_p, c_void_p]
IOKIT.IOHIDManagerScheduleWithRunLoop.restype = None
IOKIT.IOHIDManagerOpen.argtypes = [c_void_p, c_uint32]
IOKIT.IOHIDManagerOpen.restype = c_int32
IOKIT.IOHIDManagerClose.argtypes = [c_void_p, c_uint32]
IOKIT.IOHIDManagerClose.restype = c_int32
IOKIT.IOHIDDeviceRegisterInputReportCallback.argtypes = [
    c_void_p, c_uint8_p, c_long, IOHIDReportCallback, c_void_p
]
IOKIT.IOHIDDeviceRegisterInputReportCallback.restype = None
IOKIT.IOHIDDeviceGetProperty.argtypes = [c_void_p, c_void_p]
IOKIT.IOHIDDeviceGetProperty.restype = c_void_p


def cf_str(s: str) -> c_void_p:
    return CF.CFStringCreateWithCString(None, s.encode("utf-8"), kCFStringEncodingUTF8)


def cf_int(val: int) -> c_void_p:
    v = c_int32(val)
    return CF.CFNumberCreate(None, kCFNumberSInt32Type, ctypes.byref(v))


def cf_str_to_py(ref: c_void_p) -> Optional[str]:
    if not ref:
        return None
    buf = ctypes.create_string_buffer(256)
    if CF.CFStringGetCString(ref, buf, len(buf), kCFStringEncodingUTF8):
        return buf.value.decode("utf-8", errors="replace")
    return None


@dataclass
class TrackerState:
    tracker_id: int
    mac: str = ""
    batt_avail: bool = False
    batt_pct: Optional[int] = None
    batt_mv: Optional[int] = None
    plugged: bool = False
    charged: bool = False
    temp_c: Optional[float] = None
    rssi_dbm: Optional[int] = None
    runtime_s: Optional[float] = None
    svr_status: Optional[int] = None
    tracker_status: Optional[int] = None
    last_pkt_mono: Optional[float] = None
    last_batt_mono: Optional[float] = None
    first_seen_mono: Optional[float] = None
    first_batt_mono: Optional[float] = None
    first_batt_mv: Optional[int] = None
    first_batt_pct: Optional[int] = None
    first_batt_was_plugged: bool = False
    min_batt_mv: Optional[int] = None
    min_batt_pct: Optional[int] = None
    low_batt_seen_s: Optional[float] = None
    last_online_elapsed_s: Optional[float] = None
    online: bool = False
    interval_pkts: int = 0
    total_pkts: int = 0
    last_tps: float = 0.0
    offline_transitions: int = 0
    last_offline_elapsed_s: Optional[float] = None


def decode_batt(raw_batt: int, raw_batt_v: int):
    if raw_batt == 0 and raw_batt_v == 0:
        return False, None, None, False, False
    charged = raw_batt == 255
    avail = (raw_batt & 0x80) != 0 or charged
    pct = 100 if charged else (raw_batt & 0x7F)
    mv = (raw_batt_v + 245) * 10
    plugged = mv >= 4310
    return avail, pct if avail else None, mv, plugged, charged


def decode_temp(raw_temp: int) -> Optional[float]:
    if raw_temp == 0:
        return None
    return round((raw_temp - 128.5) / 2.0 + 25.0, 2)


def decode_rssi(raw_rssi: int) -> Optional[int]:
    if raw_rssi == 0:
        return None
    # Receiver stores unsigned magnitude in dBm (e.g. 42 => -42 dBm)
    return -raw_rssi if raw_rssi < 128 else (raw_rssi - 256)


def format_mac(raw6: bytes) -> str:
    # stored_tracker_addr is uint64_t little-endian; receiver `list` prints MSB..LSB
    return "".join(f"{b:02X}" for b in reversed(raw6))


class BatteryRecorder:
    def __init__(
        self,
        out_dir: Optional[Path],
        interval_s: float,
        offline_timeout_s: float,
        vid: int,
        pid: int,
        serial_filter: Optional[str],
        duration_s: Optional[float],
        expected_trackers: int,
        dry_run: bool,
        caffeinate: bool,
    ):
        self.out_dir = out_dir
        self.interval_s = interval_s
        self.offline_timeout_s = offline_timeout_s
        self.vid = vid
        self.pid = pid
        self.serial_filter = serial_filter
        self.duration_s = duration_s
        self.expected_trackers = expected_trackers
        self.dry_run = dry_run
        self.caffeinate = caffeinate
        self._caffeinate_proc = None

        self.start_wall = dt.datetime.now().astimezone()
        self.start_mono = time.monotonic()
        self.last_sample_mono = self.start_mono
        self.stop_requested = False
        self.runloop = None
        self.devices: Dict[int, tuple] = {}
        self.trackers: Dict[int, TrackerState] = {}
        self.hid_reports_total = 0
        self.hid_reports_interval = 0
        self.sample_count = 0

        self.samples_fp = None
        self.samples_writer = None
        self.wide_mv_fp = None
        self.wide_mv_writer = None
        self.wide_pct_fp = None
        self.wide_pct_writer = None
        self.wide_ids: Optional[List[int]] = None
        self.events_fp = None

        # Keep callback references alive for ctypes
        self._match_cb = IOHIDDeviceCallback(self._on_device_matched)
        self._remove_cb = IOHIDDeviceCallback(self._on_device_removed)
        self._report_cb = IOHIDReportCallback(self._on_input_report)

    def _log_event(self, msg: str) -> None:
        now = dt.datetime.now().astimezone().isoformat(timespec="seconds")
        elapsed = time.monotonic() - self.start_mono
        line = f"[{now}] (+{elapsed:8.1f}s) {msg}"
        print(line, flush=True)
        if self.events_fp:
            self.events_fp.write(line + "\n")
            self.events_fp.flush()

    def _get_tracker(self, tid: int) -> TrackerState:
        st = self.trackers.get(tid)
        if st is None:
            st = TrackerState(tracker_id=tid)
            self.trackers[tid] = st
        return st

    def _open_files(self) -> None:
        if self.dry_run or self.out_dir is None:
            return
        self.out_dir.mkdir(parents=True, exist_ok=True)
        # Update `latest` symlink in parent directory
        latest_link = self.out_dir.parent / "latest"
        try:
            if latest_link.is_symlink() or latest_link.exists():
                latest_link.unlink()
            latest_link.symlink_to(self.out_dir.name)
        except OSError:
            pass

        self.events_fp = (self.out_dir / "events.log").open("a", encoding="utf-8", buffering=1)
        self.samples_fp = (self.out_dir / "samples.csv").open("w", newline="", encoding="utf-8")
        self.samples_writer = csv.writer(self.samples_fp)
        self.samples_writer.writerow(
            [
                "iso_time",
                "elapsed_s",
                "tracker_id",
                "mac",
                "online",
                "batt_pct",
                "batt_mv",
                "plugged",
                "charged",
                "temp_c",
                "rssi_dbm",
                "tps",
                "runtime_s",
                "svr_status",
                "tracker_status",
                "pkt_age_s",
            ]
        )
        self.samples_fp.flush()

    def _init_wide_files_if_ready(self) -> None:
        if self.dry_run or self.out_dir is None or self.wide_ids is not None:
            return
        ids = sorted(self.trackers.keys())
        if not ids:
            return
        # Prefer waiting briefly until expected trackers appear (up to 5s), then lock columns
        if len(ids) < self.expected_trackers and (time.monotonic() - self.start_mono) < 5.0:
            return
        # Ensure columns cover at least 0..max(max_id, expected-1)
        max_id = max(max(ids), self.expected_trackers - 1)
        self.wide_ids = list(range(max_id + 1))

        def col_label(tid: int, suffix: str) -> str:
            st = self.trackers.get(tid)
            mac = st.mac if (st and st.mac) else f"ID{tid}"
            return f"T{tid}_{mac}_{suffix}"

        self.wide_mv_fp = (self.out_dir / "wide_mv.csv").open("w", newline="", encoding="utf-8")
        self.wide_mv_writer = csv.writer(self.wide_mv_fp)
        self.wide_mv_writer.writerow(
            ["iso_time", "elapsed_s", "elapsed_min"] + [col_label(i, "mv") for i in self.wide_ids]
        )
        self.wide_mv_fp.flush()

        self.wide_pct_fp = (self.out_dir / "wide_pct.csv").open("w", newline="", encoding="utf-8")
        self.wide_pct_writer = csv.writer(self.wide_pct_fp)
        self.wide_pct_writer.writerow(
            ["iso_time", "elapsed_s", "elapsed_min"] + [col_label(i, "pct") for i in self.wide_ids]
        )
        self.wide_pct_fp.flush()

    def _on_device_matched(self, _ctx, _res, _sender, device):
        if not device:
            return
        dev_ptr = int(device)
        if dev_ptr in self.devices:
            return

        serial_key = cf_str("SerialNumber")
        prod_key = cf_str("Product")
        serial = cf_str_to_py(IOKIT.IOHIDDeviceGetProperty(device, serial_key)) or ""
        prod = cf_str_to_py(IOKIT.IOHIDDeviceGetProperty(device, prod_key)) or "HID Device"
        CF.CFRelease(serial_key)
        CF.CFRelease(prod_key)

        if self.serial_filter and serial != self.serial_filter:
            return

        buf = (ctypes.c_uint8 * REPORT_LEN)()
        IOKIT.IOHIDDeviceRegisterInputReportCallback(
            device, buf, REPORT_LEN, self._report_cb, None
        )
        self.devices[dev_ptr] = (device, buf, serial, prod)
        self._log_event(f"HID attached: {prod} (serial={serial or 'n/a'})")

    def _on_device_removed(self, _ctx, _res, _sender, device):
        if not device:
            return
        dev_ptr = int(device)
        info = self.devices.pop(dev_ptr, None)
        if info:
            _, _, serial, prod = info
            self._log_event(f"HID detached: {prod} (serial={serial or 'n/a'})")

    def _on_input_report(self, _ctx, _res, _sender, _rtype, _rid, report_ptr, report_len):
        if report_len < RECORD_LEN or not report_ptr:
            return
        now = time.monotonic()
        raw = ctypes.string_at(report_ptr, min(int(report_len), REPORT_LEN))
        self.hid_reports_total += 1
        self.hid_reports_interval += 1

        for off in range(0, len(raw) - RECORD_LEN + 1, RECORD_LEN):
            rec = raw[off : off + RECORD_LEN]
            ptype = rec[0]

            if ptype == 0xF8 or ptype == 0xFB or ptype == 0xFE or (0xF0 <= ptype <= 0xF7):
                continue

            if ptype == 0xFF:
                tid = rec[1]
                if tid < 32:
                    st = self._get_tracker(tid)
                    mac = format_mac(rec[2:8])
                    if st.mac != mac:
                        st.mac = mac
                        self._log_event(f"Registered tracker T{tid}: {mac}")
                continue

            if ptype > 7:
                continue

            tid = rec[1]
            if tid >= 32:
                continue
            st = self._get_tracker(tid)
            if st.first_seen_mono is None:
                st.first_seen_mono = now
            st.last_pkt_mono = now
            st.interval_pkts += 1
            st.total_pkts += 1

            if not st.online:
                st.online = True
                elapsed = now - self.start_mono
                self._log_event(f"Tracker T{tid} ({st.mac or '?'}) ONLINE at +{elapsed:.1f}s")

            if ptype in (0, 2):
                avail, pct, mv, plugged, charged = decode_batt(rec[2], rec[3])
                st.batt_avail = avail
                st.batt_pct = pct
                st.batt_mv = mv
                st.plugged = plugged
                st.charged = charged
                temp = decode_temp(rec[4])
                if temp is not None:
                    st.temp_c = temp
                rssi = decode_rssi(rec[15])
                if rssi is not None:
                    st.rssi_dbm = rssi
                if avail and mv is not None:
                    st.last_batt_mono = now
                    if st.first_batt_mono is None or (st.first_batt_was_plugged and not plugged):
                        if st.first_batt_was_plugged and not plugged:
                            self._log_event(
                                f"Tracker T{tid} ({st.mac or '?'}) UNPLUGGED ({pct}%, {mv} mV) — resetting drain baseline"
                            )
                        st.first_batt_mono = now
                        st.first_batt_mv = mv
                        st.first_batt_pct = pct
                        st.first_batt_was_plugged = plugged
                    if not plugged:
                        if st.min_batt_mv is None or mv < st.min_batt_mv:
                            st.min_batt_mv = mv
                        if pct is not None and (st.min_batt_pct is None or pct < st.min_batt_pct):
                            st.min_batt_pct = pct
                    if pct is not None and pct <= 10 and not plugged and st.low_batt_seen_s is None:
                        st.low_batt_seen_s = now - self.start_mono
                        self._log_event(
                            f"Tracker T{tid} ({st.mac or '?'}) LOW BATTERY ({pct}%, {mv} mV) at +{st.low_batt_seen_s:.1f}s"
                        )
            elif ptype == 3:
                st.svr_status = rec[2]
                st.tracker_status = rec[3]
                rssi = decode_rssi(rec[15])
                if rssi is not None:
                    st.rssi_dbm = rssi
            elif ptype == 5:
                (runtime_us,) = struct.unpack_from("<Q", rec, 2)
                st.runtime_s = round(runtime_us / 1_000_000.0, 2)
                rssi = decode_rssi(rec[15])
                if rssi is not None:
                    st.rssi_dbm = rssi
            elif ptype in (6, 7):
                rssi = decode_rssi(rec[15])
                if rssi is not None:
                    st.rssi_dbm = rssi

    def _build_summary(self, now_wall: dt.datetime, now_mono: float) -> str:
        elapsed_s = now_mono - self.start_mono
        hh = int(elapsed_s // 3600)
        mm = int((elapsed_s % 3600) // 60)
        ss = int(elapsed_s % 60)
        lines = [
            f"DangoFBT BL702 Battery Drainage Session",
            f"Started : {self.start_wall.isoformat(timespec='seconds')}",
            f"Updated : {now_wall.isoformat(timespec='seconds')}  (elapsed {hh:02d}:{mm:02d}:{ss:02d}, samples={self.sample_count})",
            f"Receiver: {len(self.devices)} attached, {self.hid_reports_total} HID reports total",
            "",
            f"{'ID':<3} {'MAC':<12} {'STATE':<7} {'START':<12} {'NOW':<12} {'DROP':<11} {'RATE':<10} {'TEMP':<6} {'RSSI':<5} {'TPS':<5} {'UPTIME':<8} {'OFFLINE@':<9}",
            "-" * 110,
        ]
        for tid in sorted(self.trackers.keys()):
            st = self.trackers[tid]
            state = "PLUG" if (st.online and st.plugged) else ("ON" if st.online else "OFFLINE")
            start_s = (
                f"{st.first_batt_mv}mV/{st.first_batt_pct}%"
                if (st.first_batt_mv is not None and st.first_batt_pct is not None)
                else "-"
            )
            now_s = (
                f"{st.batt_mv}mV/{st.batt_pct}%"
                if (st.batt_mv is not None and st.batt_pct is not None)
                else "-"
            )
            if st.first_batt_mv is not None and st.batt_mv is not None:
                delta_mv = st.batt_mv - st.first_batt_mv
                delta_pct = (
                    (st.batt_pct - st.first_batt_pct)
                    if (st.first_batt_pct is not None and st.batt_pct is not None)
                    else 0
                )
                drop_s = f"{delta_mv:+d}mV/{delta_pct:+d}%"
                dt_hr = max((now_mono - (st.first_batt_mono or self.start_mono)) / 3600.0, 1e-6)
                rate_s = f"{(-delta_mv) / dt_hr:.0f}mV/h" if (not st.plugged and dt_hr >= (60.0 / 3600.0)) else "-"
            else:
                drop_s = "-"
                rate_s = "-"
            temp_s = f"{st.temp_c:.1f}C" if st.temp_c is not None else "-"
            rssi_s = f"{st.rssi_dbm}" if st.rssi_dbm is not None else "-"
            tps_s = f"{st.last_tps:.0f}" if st.online else "0"
            if st.runtime_s is not None:
                r_m = int(st.runtime_s // 60)
                r_s = int(st.runtime_s % 60)
                up_s = f"{r_m}m{r_s:02d}s"
            else:
                up_s = "-"
            if not st.online and st.last_offline_elapsed_s is not None:
                oh = int(st.last_offline_elapsed_s // 3600)
                om = int((st.last_offline_elapsed_s % 3600) // 60)
                off_s = f"{oh:02d}h{om:02d}m"
            else:
                off_s = "-"
            lines.append(
                f"T{tid:<2} {st.mac or '-':<12} {state:<7} {start_s:<12} {now_s:<12} {drop_s:<11} {rate_s:<10} {temp_s:<6} {rssi_s:<5} {tps_s:<5} {up_s:<8} {off_s:<9}"
            )
        return "\n".join(lines) + "\n"

    def _emit_sample(self, now_mono: float) -> None:
        dt_s = max(now_mono - self.last_sample_mono, 1e-3)
        self.last_sample_mono = now_mono
        now_wall = dt.datetime.now().astimezone()
        iso = now_wall.isoformat(timespec="seconds")
        elapsed_s = round(now_mono - self.start_mono, 2)
        elapsed_min = round(elapsed_s / 60.0, 3)

        self.sample_count += 1
        self._init_wide_files_if_ready()

        for tid in sorted(self.trackers.keys()):
            st = self.trackers[tid]
            age_s = (now_mono - st.last_pkt_mono) if st.last_pkt_mono is not None else None
            was_online = st.online
            if age_s is None or age_s > self.offline_timeout_s:
                st.online = False
                if was_online:
                    st.offline_transitions += 1
                    st.last_offline_elapsed_s = elapsed_s
                    self._log_event(
                        f"Tracker T{tid} ({st.mac or '?'}) OFFLINE at +{elapsed_s:.1f}s "
                        f"(last batt={st.batt_mv} mV / {st.batt_pct}%)"
                    )
            else:
                st.online = True
                st.last_online_elapsed_s = elapsed_s

            st.last_tps = round(st.interval_pkts / dt_s, 1)
            st.interval_pkts = 0

            if self.samples_writer:
                self.samples_writer.writerow(
                    [
                        iso,
                        f"{elapsed_s:.2f}",
                        tid,
                        st.mac,
                        1 if st.online else 0,
                        "" if st.batt_pct is None else st.batt_pct,
                        "" if st.batt_mv is None else st.batt_mv,
                        1 if st.plugged else 0,
                        1 if st.charged else 0,
                        "" if st.temp_c is None else f"{st.temp_c:.2f}",
                        "" if st.rssi_dbm is None else st.rssi_dbm,
                        f"{st.last_tps:.1f}",
                        "" if st.runtime_s is None else f"{st.runtime_s:.2f}",
                        "" if st.svr_status is None else st.svr_status,
                        "" if st.tracker_status is None else st.tracker_status,
                        "" if age_s is None else f"{age_s:.2f}",
                    ]
                )

        if self.samples_fp:
            self.samples_fp.flush()

        if self.wide_ids is not None and self.wide_mv_writer and self.wide_pct_writer:
            mv_row = [iso, f"{elapsed_s:.2f}", f"{elapsed_min:.3f}"]
            pct_row = [iso, f"{elapsed_s:.2f}", f"{elapsed_min:.3f}"]
            for tid in self.wide_ids:
                st = self.trackers.get(tid)
                if st and st.online and st.batt_mv is not None:
                    mv_row.append(st.batt_mv)
                    pct_row.append("" if st.batt_pct is None else st.batt_pct)
                else:
                    mv_row.append("")
                    pct_row.append("")
            self.wide_mv_writer.writerow(mv_row)
            self.wide_pct_writer.writerow(pct_row)
            self.wide_mv_fp.flush()
            self.wide_pct_fp.flush()

        summary_txt = self._build_summary(now_wall, now_mono)
        if not self.dry_run and self.out_dir is not None:
            tmp = self.out_dir / ".summary.txt.tmp"
            tmp.write_text(summary_txt, encoding="utf-8")
            tmp.replace(self.out_dir / "summary.txt")
        else:
            print("\n" + summary_txt, flush=True)

        self.hid_reports_interval = 0

    def request_stop(self, signum=None, _frame=None) -> None:
        if not self.stop_requested:
            self.stop_requested = True
            self._log_event(f"Stop requested (signal={signum})")
            if self.runloop:
                CF.CFRunLoopStop(self.runloop)

    def run(self) -> int:
        self._open_files()
        self._log_event(
            f"Battery recorder starting (VID=0x{self.vid:04x} PID=0x{self.pid:04x}, "
            f"interval={self.interval_s}s, out={self.out_dir or 'stdout-only'})"
        )

        mgr = IOKIT.IOHIDManagerCreate(None, kIOHIDOptionsTypeNone)
        if not mgr:
            self._log_event("ERROR: IOHIDManagerCreate failed")
            return 1

        match = CF.CFDictionaryCreateMutable(
            None, 0, kCFTypeDictionaryKeyCallBacks, kCFTypeDictionaryValueCallBacks
        )
        vid_k, pid_k = cf_str("VendorID"), cf_str("ProductID")
        vid_v, pid_v = cf_int(self.vid), cf_int(self.pid)
        CF.CFDictionarySetValue(match, vid_k, vid_v)
        CF.CFDictionarySetValue(match, pid_k, pid_v)
        IOKIT.IOHIDManagerSetDeviceMatching(mgr, match)
        CF.CFRelease(vid_k)
        CF.CFRelease(pid_k)
        CF.CFRelease(vid_v)
        CF.CFRelease(pid_v)
        CF.CFRelease(match)

        IOKIT.IOHIDManagerRegisterDeviceMatchingCallback(mgr, self._match_cb, None)
        IOKIT.IOHIDManagerRegisterDeviceRemovalCallback(mgr, self._remove_cb, None)

        self.runloop = CF.CFRunLoopGetCurrent()
        IOKIT.IOHIDManagerScheduleWithRunLoop(mgr, self.runloop, kCFRunLoopDefaultMode)
        rc = IOKIT.IOHIDManagerOpen(mgr, kIOHIDOptionsTypeNone)
        if rc != 0:
            self._log_event(f"ERROR: IOHIDManagerOpen returned 0x{rc & 0xFFFFFFFF:08x}")
            CF.CFRelease(mgr)
            return 1

        signal.signal(signal.SIGTERM, self.request_stop)
        signal.signal(signal.SIGINT, self.request_stop)

        if self.caffeinate and not self.dry_run and os.path.exists("/usr/bin/caffeinate"):
            try:
                self._caffeinate_proc = subprocess.Popen(
                    ["/usr/bin/caffeinate", "-i", "-w", str(os.getpid())],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
            except OSError:
                self._caffeinate_proc = None

        next_sample = time.monotonic() + min(2.0, self.interval_s)
        end_mono = (self.start_mono + self.duration_s) if self.duration_s else None

        try:
            while not self.stop_requested:
                now = time.monotonic()
                if end_mono is not None and now >= end_mono:
                    break
                wait = min(0.25, max(0.02, next_sample - now))
                if end_mono is not None:
                    wait = min(wait, max(0.02, end_mono - now))
                CF.CFRunLoopRunInMode(kCFRunLoopDefaultMode, wait, False)

                now = time.monotonic()
                if now >= next_sample:
                    self._emit_sample(now)
                    while next_sample <= now:
                        next_sample += self.interval_s

            # Emit one final sample on clean shutdown
            self._emit_sample(time.monotonic())
            self._log_event("Battery recorder stopped cleanly")
        finally:
            if self._caffeinate_proc is not None:
                try:
                    self._caffeinate_proc.terminate()
                except OSError:
                    pass
            IOKIT.IOHIDManagerClose(mgr, kIOHIDOptionsTypeNone)
            CF.CFRelease(mgr)
            for fp in (self.samples_fp, self.wide_mv_fp, self.wide_pct_fp, self.events_fp):
                if fp:
                    try:
                        fp.flush()
                        fp.close()
                    except OSError:
                        pass
        return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="DangoFBT BL702 multi-tracker battery drainage recorder")
    ap.add_argument("--out-root", default=str(Path(__file__).resolve().parents[1] / "logs/battery_drain"), help="Base log directory")
    ap.add_argument("--session", default="", help="Optional session folder name (default: YYYYMMDD_HHMMSS)")
    ap.add_argument("--interval", type=float, default=10.0, help="Sample interval in seconds (default: 10)")
    ap.add_argument("--offline-timeout", type=float, default=20.0, help="Seconds without packets before marking offline")
    ap.add_argument("--expected-trackers", type=int, default=6, help="Expected number of trackers for wide CSV columns")
    ap.add_argument("--vid", type=lambda x: int(x, 0), default=DEFAULT_VID)
    ap.add_argument("--pid", type=lambda x: int(x, 0), default=DEFAULT_PID)
    ap.add_argument("--serial", default="", help="Optional receiver USB serial filter")
    ap.add_argument("--duration", type=float, default=0.0, help="Optional duration in seconds (0 = run until stopped)")
    ap.add_argument("--dry-run", action="store_true", help="Print live table to stdout without writing files")
    ap.add_argument("--no-caffeinate", action="store_true", help="Do not hold idle sleep assertion")
    args = ap.parse_args()

    out_dir = None
    if not args.dry_run:
        stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        name = f"{stamp}_{args.session}" if args.session else stamp
        out_dir = Path(args.out_root) / name

    rec = BatteryRecorder(
        out_dir=out_dir,
        interval_s=args.interval,
        offline_timeout_s=args.offline_timeout,
        vid=args.vid,
        pid=args.pid,
        serial_filter=args.serial or None,
        duration_s=args.duration if args.duration > 0 else None,
        expected_trackers=args.expected_trackers,
        dry_run=args.dry_run,
        caffeinate=not args.no_caffeinate,
    )
    return rec.run()


if __name__ == "__main__":
    sys.exit(main())
