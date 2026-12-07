#!/usr/bin/env python3
"""Proves check_serial.py catches what it claims to, using sim_device.py (no hardware).

Each case starts a simulator with an injected fault and asserts the checker's verdict and
that the expected requirement IDs fail. Cases run in parallel; about 80 s in total.
"""

from __future__ import annotations

import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
PY = sys.executable
# Simulator runs must not land in tests/logs, which holds real hardware evidence.
LOG_DIR = tempfile.mkdtemp(prefix="synapsense-selftest-")

# (name, sim args, checker args, expected exit code, requirement IDs that must FAIL)
CASES = [
    ("imu contract, healthy", ["--stage", "imu"], ["contract", "--stage", "imu", "--seconds", "12"], 0, []),
    ("full contract, healthy", ["--stage", "full"], ["contract", "--stage", "full", "--seconds", "12"], 0, []),
    ("rate 46 Hz declared 52", ["--stage", "imu", "--fault", "rate"], ["contract", "--stage", "imu", "--seconds", "8"], 1, ["A3"]),
    ("sample gaps", ["--stage", "imu", "--fault", "gap"], ["contract", "--stage", "imu", "--seconds", "8"], 1, ["A4"]),
    ("missing gz channel", ["--stage", "imu", "--fault", "nochan"], ["contract", "--stage", "imu", "--seconds", "8"], 1, ["S3"]),
    ("no #INFO", ["--stage", "imu", "--fault", "noinfo"], ["contract", "--stage", "imu", "--seconds", "6"], 1, ["S2"]),
    ("drop counter rising", ["--stage", "imu", "--fault", "drop"], ["contract", "--stage", "imu", "--seconds", "12"], 1, ["A4"]),
    ("LED timer frozen", ["--stage", "imu", "--fault", "ledstuck"], ["contract", "--stage", "imu", "--seconds", "12"], 1, ["L6"]),
    ("dump", ["--stage", "imu"], ["dump"], 0, []),
    ("IMU fault and recovery", ["--stage", "full"], ["fault"], 0, []),
    ("IMU never recovers", ["--stage", "full", "--fault", "norecover"], ["fault"], 1, ["A1"]),
    ("silent IMU stall", ["--stage", "full", "--fault", "nofault"], ["fault"], 1, ["A1"]),
    ("scenario seizure, healthy", ["--motion", "seizure"], ["scenario", "seizure", "--no-prompt"], 0, []),
    ("scenario seizure, starts in cooldown", ["--motion", "seizure", "--fault", "cooldown"], ["scenario", "seizure", "--no-prompt"], 0, []),
    ("scenario seizure, double alert", ["--motion", "seizure", "--fault", "double"], ["scenario", "seizure", "--no-prompt"], 1, ["D"]),
    ("scenario short_shake, healthy", ["--motion", "short_shake"], ["scenario", "short_shake", "--no-prompt"], 0, []),
    ("scenario seizure, missed", ["--motion", "rest"], ["scenario", "seizure", "--no-prompt"], 1, ["D"]),
]


def run(case):
    name, sim_args, chk_args, want_rc, want_fail = case
    sim = subprocess.Popen([PY, str(HERE / "sim_device.py"), "--seconds", "120", *sim_args],
                           stdout=subprocess.PIPE, text=True)
    try:
        pty = sim.stdout.readline().strip()
        res = subprocess.run([PY, str(HERE / "check_serial.py"), "--port", pty, "--log-dir", LOG_DIR, *chk_args],
                             capture_output=True, text=True, timeout=150)
    finally:
        sim.kill()
    failed_ids = set(re.findall(r"^\[FAIL\] (\S+)", res.stdout, re.M))
    ok = res.returncode == want_rc and all(f in failed_ids for f in want_fail)
    detail = f"exit {res.returncode} (want {want_rc}), failed {sorted(failed_ids) or '-'} (want {want_fail or '-'})"
    return name, ok, detail, res.stdout


def main() -> int:
    with ThreadPoolExecutor(max_workers=len(CASES)) as ex:
        results = list(ex.map(run, CASES))
    bad = 0
    for name, ok, detail, out in results:
        print(f"[{'PASS' if ok else 'FAIL'}] {name:<34} {detail}")
        if not ok:
            bad += 1
            print("      " + out.replace("\n", "\n      ")[-3000:])
    print(f"\nselftest: {len(results) - bad}/{len(results)} cases behaved as expected")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
