#!/usr/bin/env bash
set -euo pipefail

LABEL="com.dangofbt.bl702.battery-recorder"
PLIST="$HOME/Library/LaunchAgents/${LABEL}.plist"
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RECORDER="${REPO_ROOT}/tools/battery_recorder.py"
LOG_ROOT="${REPO_ROOT}/logs/battery_drain"
DOMAIN="gui/$(id -u)"
INTERVAL="${BATTERY_INTERVAL:-10}"

write_plist() {
    local session_name="${1:-}"
    mkdir -p "$HOME/Library/LaunchAgents" "$LOG_ROOT"

    local session_xml=""
    if [[ -n "$session_name" ]]; then
        session_xml="        <string>--session</string>
        <string>${session_name}</string>"
    fi

    cat > "$PLIST" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>Label</key>
    <string>${LABEL}</string>
    <key>ProgramArguments</key>
    <array>
        <string>/usr/bin/python3</string>
        <string>-u</string>
        <string>${RECORDER}</string>
        <string>--out-root</string>
        <string>${LOG_ROOT}</string>
        <string>--interval</string>
        <string>${INTERVAL}</string>
${session_xml}
    </array>
    <key>WorkingDirectory</key>
    <string>${REPO_ROOT}</string>
    <key>RunAtLoad</key>
    <false/>
    <key>KeepAlive</key>
    <dict>
        <key>SuccessfulExit</key>
        <false/>
    </dict>
    <key>ProcessType</key>
    <string>Background</string>
    <key>StandardOutPath</key>
    <string>${LOG_ROOT}/launchd.out.log</string>
    <key>StandardErrorPath</key>
    <string>${LOG_ROOT}/launchd.err.log</string>
</dict>
</plist>
EOF
    plutil -lint "$PLIST" >/dev/null
}

is_loaded() {
    launchctl print "${DOMAIN}/${LABEL}" >/dev/null 2>&1
}

cmd_install() {
    write_plist "${1:-}"
    echo "Installed LaunchAgent (idle, RunAtLoad=false): ${PLIST}"
}

cmd_start() {
    local session_name="${1:-}"
    if is_loaded; then
        echo "Stopping existing ${LABEL} instance before starting new session..."
        launchctl bootout "${DOMAIN}/${LABEL}" 2>/dev/null || true
        sleep 1
    fi
    write_plist "$session_name"
    launchctl bootstrap "${DOMAIN}" "$PLIST"
    launchctl kickstart -k "${DOMAIN}/${LABEL}"
    sleep 1
    echo "Started ${LABEL} via launchctl (${DOMAIN}/${LABEL})"
    if [[ -L "${LOG_ROOT}/latest" ]]; then
        echo "Session dir: ${LOG_ROOT}/$(readlink "${LOG_ROOT}/latest")"
    fi
    echo "Check live status: ${REPO_ROOT}/tools/battery_drain_ctl.sh status"
    echo "Stop recording   : ${REPO_ROOT}/tools/battery_drain_ctl.sh stop"
}

cmd_stop() {
    if is_loaded; then
        launchctl bootout "${DOMAIN}/${LABEL}" 2>/dev/null || true
        # Wait briefly for graceful SIGTERM flush
        for _ in 1 2 3 4 5; do
            if ! pgrep -f "${RECORDER}" >/dev/null 2>&1; then
                break
            fi
            sleep 0.5
        done
        echo "Stopped ${LABEL}."
    else
        echo "${LABEL} is not loaded."
    fi
    if [[ -f "${LOG_ROOT}/latest/summary.txt" ]]; then
        echo ""
        cat "${LOG_ROOT}/latest/summary.txt"
    fi
}

cmd_status() {
    if is_loaded; then
        echo "launchd job: LOADED (${DOMAIN}/${LABEL})"
        launchctl print "${DOMAIN}/${LABEL}" 2>/dev/null | grep -E "state =|pid =|last exit code =" | sed 's/^[[:space:]]*/  /' || true
    else
        echo "launchd job: STOPPED (${LABEL} not loaded)"
    fi
    if [[ -L "${LOG_ROOT}/latest" ]]; then
        local target
        target="$(readlink "${LOG_ROOT}/latest")"
        echo "Latest session: ${LOG_ROOT}/${target}"
    fi
    if [[ -f "${LOG_ROOT}/latest/summary.txt" ]]; then
        echo ""
        cat "${LOG_ROOT}/latest/summary.txt"
    fi
}

cmd_tail() {
    if [[ ! -d "${LOG_ROOT}/latest" ]]; then
        echo "No recording session found in ${LOG_ROOT}" >&2
        exit 1
    fi
    echo "=== Last 10 rows of wide_mv.csv ==="
    [[ -f "${LOG_ROOT}/latest/wide_mv.csv" ]] && tail -n 10 "${LOG_ROOT}/latest/wide_mv.csv" || true
    echo ""
    echo "=== Tailing events.log (Ctrl-C to exit) ==="
    tail -n 20 -f "${LOG_ROOT}/latest/events.log"
}

cmd_test() {
    local secs="${1:-6}"
    echo "Running ${secs}s foreground dry-run against live receiver (no files written, test mode untouched)..."
    /usr/bin/python3 -u "${RECORDER}" --dry-run --interval 3 --duration "${secs}" --no-caffeinate
}

usage() {
    cat <<EOF
Usage: $(basename "$0") <command> [args]

Commands:
  install [name]   Install LaunchAgent plist (idle, does not start)
  start [name]     Start background battery drainage recording via launchctl
  stop             Gracefully stop recording and print final summary
  status           Show launchd state and live 6-tracker comparison table
  tail             Show recent wide_mv.csv rows and follow events.log
  test [seconds]   Foreground dry-run against live receiver (default 6s)

Env vars:
  BATTERY_INTERVAL Sample interval in seconds (default: 10)
EOF
}

case "${1:-}" in
    install) cmd_install "${2:-}" ;;
    start)   cmd_start "${2:-}" ;;
    stop)    cmd_stop ;;
    status)  cmd_status ;;
    tail)    cmd_tail ;;
    test)    cmd_test "${2:-6}" ;;
    *)       usage; exit 1 ;;
esac
