"""Single source of truth for the SynapSense device contracts (REQUIREMENTS.md S, A, D, B).

Used by check_serial.py, check_ble.py and sim_device.py so the checkers and the simulator
cannot drift apart. If you change a number here, change REQUIREMENTS.md in the same commit.
"""

from __future__ import annotations

import re
import time
from dataclasses import dataclass, field

# ---------------------------------------------------------------- serial / Teleplot (S)

BAUD = 115200
RAW_CHANNELS = ["ax", "ay", "az", "gx", "gy", "gz", "amag", "gmag"]
FEATURE_CHANNELS = ["energy", "p2p", "domf", "rhythm", "score", "state"]
INFO_KEYS = ["fw", "fs", "win", "hop", "arange", "grange"]
STAT_KEYS = ["up", "state", "ble", "sub", "drop", "clip", "batt", "led"]
STATES = {0: "MONITOR", 1: "CANDIDATE", 2: "ALARM", 3: "COOLDOWN", 4: "FAULT"}

STAT_PERIOD_MS = 5000
STAT_TOLERANCE_MS = 300

FS_MIN, FS_MAX = 25, 104          # S2 / A3 allowed declared sample rates
RATE_TOLERANCE = 0.03             # A3: measured rate within 3 % of declared
WINDOW_S_MIN, WINDOW_S_MAX = 2.0, 5.0
HOP_S_MAX = 1.0
MIN_ARANGE_G, MIN_GRANGE_DPS = 8, 1000

REST_AMAG_MEAN = (0.94, 1.06)     # A5
REST_AMAG_STD_MAX = 0.02
REST_GMAG_MEAN_MAX = 2.0

SNAPSHOT_SECONDS = 10             # A8 / A9

# D: detection timing
DETECT_LATENCY_MAX_S = 20.0       # #EVT within this many seconds of convulsion onset
CLEAR_AFTER_OFFSET_MAX_S = 30.0   # #CLR within this many seconds after motion stops
ONSET_DEVIATION_G = 0.5           # |amag - 1 g| above this marks vigorous motion

TELE_RE = re.compile(r"^>([A-Za-z_]\w*):(\d+):(-?\d+(?:\.\d+)?)(?:\|\w*)?$")
TAG_RE = re.compile(r"^#([A-Z]+)(?:\s+(.*))?$")
KV_RE = re.compile(r"(\w+)=(\S+)")
DUMP_ROW_RE = re.compile(r"^-?\d+(?:\.\d+)?(?:,-?\d+(?:\.\d+)?){5}$")

# ---------------------------------------------------------------- BLE (B)

DEVICE_NAME = "Glen"
SERVICE_UUID = "d96e0001-3b84-4843-8030-0cfb9656eb19"
ALERT_UUID = "d96e0002-3b84-4843-8030-0cfb9656eb19"
STATUS_UUID = "d96e0003-3b84-4843-8030-0cfb9656eb19"
CONTROL_UUID = "d96e0004-3b84-4843-8030-0cfb9656eb19"
BATTERY_SERVICE_UUID = "0000180f-0000-1000-8000-00805f9b34fb"
DEVICE_INFO_SERVICE_UUID = "0000180a-0000-1000-8000-00805f9b34fb"
USER_DESCRIPTION_UUID = "00002901-0000-1000-8000-00805f9b34fb"

MAX_PAYLOAD = 20
ALERT_TYPES = ["NONE", "PRE", "EVT", "CLR", "CAN", "TST", "FLT"]
ALERT_RE = re.compile(r"^(NONE|PRE|EVT|CLR|CAN|TST|FLT),(\d{1,5}),(\d{1,3}),(\d{1,6})$")
STATUS_RE = re.compile(r"^ST,([0-4]),(\d{1,3}|-),(\d{1,6})$")
CONTROL_COMMANDS = ["TEST", "ACK", "CANCEL"]

ALERT_LATENCY_MAX_S = 2.0         # B5
BLE_STATUS_PERIOD_S = 10.0        # B6
BLE_STATUS_TOLERANCE_S = 1.5
READVERTISE_MAX_S = 5.0           # B8, measured from the host (device budget is 2 s)


# ---------------------------------------------------------------- line parsing


@dataclass
class Tele:
    name: str
    t_ms: int
    value: float
    host_t: float


@dataclass
class Tag:
    name: str
    kv: dict[str, str]
    raw: str
    host_t: float

    @property
    def t_ms(self) -> int | None:
        v = self.kv.get("t")
        return int(v) if v is not None and v.isdigit() else None


@dataclass
class Text:
    text: str
    host_t: float


@dataclass
class BadTele:
    """A line that starts with '>' but does not match the Teleplot format."""

    text: str
    host_t: float


def parse_line(line: str, host_t: float | None = None) -> Tele | Tag | Text | BadTele:
    host_t = time.monotonic() if host_t is None else host_t
    line = line.strip()
    if line.startswith(">"):
        m = TELE_RE.match(line)
        if not m:
            return BadTele(line, host_t)
        return Tele(m.group(1), int(m.group(2)), float(m.group(3)), host_t)
    if line.startswith("#"):
        m = TAG_RE.match(line)
        if m:
            kv = dict(KV_RE.findall(m.group(2) or ""))
            return Tag(m.group(1), kv, line, host_t)
    return Text(line, host_t)


# ---------------------------------------------------------------- reporting


@dataclass
class Result:
    rid: str
    level: str  # MUST or SHOULD
    desc: str
    ok: bool
    detail: str = ""


@dataclass
class Report:
    title: str
    results: list[Result] = field(default_factory=list)

    def check(self, rid: str, desc: str, ok: bool, detail: str = "", level: str = "MUST") -> bool:
        self.results.append(Result(rid, level, desc, bool(ok), detail))
        return bool(ok)

    @property
    def passed(self) -> bool:
        return all(r.ok for r in self.results if r.level == "MUST")

    def print(self) -> None:
        print(f"\n=== {self.title} ===")
        w = max((len(r.rid) for r in self.results), default=4)
        for r in self.results:
            mark = "PASS" if r.ok else ("FAIL" if r.level == "MUST" else "WARN")
            line = f"[{mark}] {r.rid:<{w}} {r.level:<6} {r.desc}"
            if r.detail:
                line += f"  ({r.detail})"
            print(line)
        n_fail = sum(1 for r in self.results if not r.ok and r.level == "MUST")
        n_warn = sum(1 for r in self.results if not r.ok and r.level != "MUST")
        verdict = "PASSED" if self.passed else "FAILED"
        print(f"--- {verdict}: {len(self.results)} checks, {n_fail} MUST failures, {n_warn} SHOULD warnings")
