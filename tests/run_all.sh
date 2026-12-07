#!/usr/bin/env bash
# Runs every automated check in the acceptance order (REQUIREMENTS.md section 9) and prints a
# pass/fail summary. Board checks run only if the XIAO is plugged in.
#
#   tests/run_all.sh            host checks + board checks against the firmware already on the board
#   tests/run_all.sh --upload   also flash the detection firmware (app) first
#
# Close Teleplot / serial monitors first: the board checks need the serial port.
# Keep the board flat and still during the board checks.
set -u
cd "$(dirname "$0")/.."
PIO="$HOME/.platformio/penv/bin/pio"
PY="tests/.venv/bin/python"
UPLOAD=0
[ "${1:-}" = "--upload" ] && UPLOAD=1

results=()
step() {
  local name=$1
  shift
  printf '\n\033[1m=== %s\033[0m\n' "$name"
  if "$@"; then results+=("PASS  $name"); else results+=("FAIL  $name"); fi
}

step "Detector unit tests (no board)" bash -c "cd firmware && '$PIO' test -e native"
step "Checker self-test (no board, ~80 s)" "$PY" tests/selftest.py
step "Build all firmware (0 warnings expected)" bash -c "cd firmware && '$PIO' run -e app -e imu_bringup -e ble_bringup"

if "$PY" tests/check_serial.py ports | grep -q "XIAO"; then
  if [ $UPLOAD = 1 ]; then
    step "Upload detection firmware" bash -c "cd firmware && '$PIO' run -e app -t upload"
    sleep 6  # boot + 2.5 s IMU calibration
  fi
  step "Serial contract (board flat and still, 20 s)" "$PY" tests/check_serial.py contract --seconds 20
  step "Data window and dump" "$PY" tests/check_serial.py dump
  step "IMU fault and recovery (cuts IMU power ~3 s)" "$PY" tests/check_serial.py fault
  step "Bluetooth contract (this Mac as the phone, ~75 s)" "$PY" tests/check_ble.py --serial auto
else
  results+=("SKIP  Board checks (no XIAO found on USB)")
fi

printf '\n\033[1m=== Summary\033[0m\n'
for r in "${results[@]}"; do
  case $r in
    PASS*) printf '\033[32m%s\033[0m\n' "$r" ;;
    FAIL*) printf '\033[31m%s\033[0m\n' "$r" ;;
    *) printf '%s\n' "$r" ;;
  esac
done
cat <<'EOF'

Logs: tests/logs/
Next, wearing the board (prompts you through each motion):
  tests/.venv/bin/python tests/check_serial.py scenario --list
  tests/.venv/bin/python tests/check_serial.py scenario seizure
EOF
