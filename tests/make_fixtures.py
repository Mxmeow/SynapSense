#!/usr/bin/env python3
"""Turns scenario logs recorded on the board into replay fixtures for firmware/test/test_recorded.

Each fixture holds the raw 6-axis stream (g, dps) from WARMUP_S before the scenario's start
(the #INFO the scenario sends) to the end of the log, so the detector's window is full when the
scenario begins. Header line: '# scenario=<name> fs=<Hz> start=<sample index of scenario t=0>'.

  tests/.venv/bin/python tests/make_fixtures.py tests/logs/*_seizure.log tests/logs/<stamp>_run.log=run_2 ...

The fixture is named after the scenario in the log file name (<stamp>_<scenario>.log), or after
the name given with '=<name>' when one scenario has several recordings.
"""

from __future__ import annotations

import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
OUT = HERE.parent / "firmware" / "test" / "fixtures"
WARMUP_S = 10.0
AXES = ["ax", "ay", "az", "gx", "gy", "gz"]
TELE = re.compile(r">(ax|ay|az|gx|gy|gz):(\d+):(-?\d+(?:\.\d+)?)$")
INFO = re.compile(r" #INFO t=(\d+) .*?\bfs=([\d.]+)")


def convert(log: Path, name: str | None = None) -> Path:
    scenario = log.stem.split("_", 1)[1]
    name = name or scenario
    lines = log.read_text().splitlines()
    infos = [m for line in lines if (m := INFO.search(line))]
    if not infos:
        raise SystemExit(f"{log}: no #INFO line, not a scenario log")
    t0, fs = int(infos[-1].group(1)), float(infos[-1].group(2))

    samples: dict[int, dict[str, str]] = {}
    for line in lines:
        if m := TELE.search(line):
            samples.setdefault(int(m.group(2)), {})[m.group(1)] = m.group(3)
    rows = [(t, s) for t, s in sorted(samples.items()) if len(s) == 6 and t >= t0 - WARMUP_S * 1000]
    start = next(i for i, (t, _) in enumerate(rows) if t >= t0)

    OUT.mkdir(parents=True, exist_ok=True)
    out = OUT / f"{name}.csv"
    with out.open("w") as f:
        f.write(f"# scenario={scenario} fs={fs} start={start} source={log.name}\n")
        for _, s in rows:
            f.write(",".join(s[a] for a in AXES) + "\n")
    print(f"{out.relative_to(HERE.parent)}: {len(rows)} samples ({len(rows) / fs:.0f} s), scenario starts at {start}")
    return out


if __name__ == "__main__":
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    for arg in sys.argv[1:]:
        path, _, name = arg.partition("=")
        convert(Path(path), name or None)
