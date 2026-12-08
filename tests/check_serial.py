#!/usr/bin/env python3
"""Checks the SynapSense USB serial / Teleplot contract and the detection scenarios.

  check_serial.py ports                         list candidate serial ports
  check_serial.py contract [--stage imu|full]   board at rest: S2-S5, A1, A3-A5, A7 (+ D1, D2 for full)
  check_serial.py dump                          S7, A8, A9: test snapshot and chunked dump
  check_serial.py scenario NAME                 D-scenarios; prompts the operator, logs to tests/logs/
  check_serial.py scenario --list               show the scenario table

Close Teleplot (or any serial monitor) first: only one program can read the port.
Exit code is 0 only if every MUST check passed.
"""

from __future__ import annotations

import argparse
import datetime as dt
import math
import statistics
import sys
import threading
import time
from pathlib import Path

import serial
from serial.tools import list_ports

import synap_contract as C

LOG_DIR = Path(__file__).resolve().parent / "logs"
XIAO_VID = 0x2886


# ---------------------------------------------------------------- serial session


class Session:
    """Reads lines in a background thread and keeps every parsed line with its host time."""

    def __init__(self, port: str, log_name: str | None = None, log_dir: Path = LOG_DIR):
        self.ser = serial.Serial(port, C.BAUD, timeout=0.1)
        self.items: list = []
        self.lock = threading.Lock()
        self._stop = threading.Event()
        self.log = None
        if log_name:
            log_dir.mkdir(parents=True, exist_ok=True)
            stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
            self.log_path = log_dir / f"{stamp}_{log_name}.log"
            self.log = open(self.log_path, "w")
        self.ser.reset_input_buffer()
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self) -> None:
        buf = b""
        while not self._stop.is_set():
            try:
                chunk = self.ser.read(4096)
            except (serial.SerialException, OSError):
                break
            if not chunk:
                continue
            buf += chunk
            *lines, buf = buf.split(b"\n")
            now = time.monotonic()
            parsed = []
            for raw in lines:
                text = raw.decode("ascii", errors="replace").strip()
                if not text:
                    continue
                parsed.append(C.parse_line(text, now))
                if self.log:
                    self.log.write(f"{now:.3f} {text}\n")
            with self.lock:
                self.items.extend(parsed)

    def send(self, text: str) -> None:
        self.ser.write(text.encode("ascii") + b"\n")
        self.ser.flush()
        if self.log:
            self.log.write(f"{time.monotonic():.3f} <<< {text}\n")

    def mark(self) -> int:
        with self.lock:
            return len(self.items)

    def since(self, mark: int = 0) -> list:
        with self.lock:
            return list(self.items[mark:])

    def find_tag(self, name: str, mark: int = 0, pred=None) -> C.Tag | None:
        for it in self.since(mark):
            if isinstance(it, C.Tag) and it.name == name and (pred is None or pred(it)):
                return it
        return None

    def wait_tag(self, name: str, timeout: float, mark: int = 0, pred=None) -> C.Tag | None:
        end = time.monotonic() + timeout
        while True:
            found = self.find_tag(name, mark, pred)
            if found or time.monotonic() >= end:
                return found
            time.sleep(0.05)

    def close(self) -> None:
        self._stop.set()
        self.thread.join(timeout=1)
        self.ser.close()
        if self.log:
            self.log.close()


def auto_port() -> str:
    xiao = [p.device for p in list_ports.comports() if p.vid == XIAO_VID]
    if len(xiao) == 1:
        return xiao[0]
    usb = [p.device for p in list_ports.comports() if "usbmodem" in p.device]
    if len(xiao) == 0 and len(usb) == 1:
        return usb[0]
    found = ", ".join(p.device for p in list_ports.comports()) or "none"
    sys.exit(f"Could not pick a port automatically (ports: {found}). Pass --port.")


def info_fs(items) -> tuple[C.Tag | None, float]:
    info = next((it for it in items if isinstance(it, C.Tag) and it.name == "INFO"), None)
    try:
        fs = float(info.kv["fs"]) if info else 0.0
    except (KeyError, ValueError):
        fs = 0.0
    return info, fs


def series(items, name: str) -> list[C.Tele]:
    return [it for it in items if isinstance(it, C.Tele) and it.name == name]


def tags(items, name: str) -> list[C.Tag]:
    return [it for it in items if isinstance(it, C.Tag) and it.name == name]


def stat_ints(stats: list[C.Tag], key: str) -> list[int]:
    out = []
    for s in stats:
        try:
            out.append(int(s.kv[key]))
        except (KeyError, ValueError):
            pass
    return out


# ---------------------------------------------------------------- contract


def check_contract(sess: Session, seconds: float, stage: str) -> C.Report:
    rep = C.Report(f"Serial contract ({stage} stage, board still and flat, {seconds:.0f} s)")
    mark = sess.mark()
    sess.send("i")
    time.sleep(seconds)
    items = sess.since(mark)

    # S2 info line
    info, fs = info_fs(items)
    rep.check("S2", "#INFO answered within the run", info is not None)
    if info:
        missing = [k for k in C.INFO_KEYS if k not in info.kv]
        rep.check("S2", "#INFO has fw fs win hop arange grange", not missing, f"missing {missing}" if missing else info.raw)
        rep.check("S2", f"declared fs in {C.FS_MIN}..{C.FS_MAX} Hz", C.FS_MIN <= fs <= C.FS_MAX, f"fs={fs:g}")
    if fs <= 0:
        return rep

    # A1 / S6 faults
    faults = tags(items, "FAULT")
    rep.check("A1", "no #FAULT reported (IMU WHO_AM_I ok)", not faults, faults[0].raw if faults else "")

    # S3 telemetry format and presence
    bad = [it for it in items if isinstance(it, C.BadTele)]
    rep.check("S3", "every '>' line is valid timestamped Teleplot", not bad, bad[0].text[:60] if bad else "")
    ax = series(items, "ax")
    span_s = (ax[-1].t_ms - ax[0].t_ms) / 1000 if len(ax) > 1 else 0.0
    rep.check("S3", f"raw stream covers >= 80% of the run", span_s >= 0.8 * seconds, f"{span_s:.1f} s of data")
    for ch in C.RAW_CHANNELS:
        n = len(series(items, ch))
        rep.check("S3", f"channel >{ch} at full rate", span_s > 0 and n >= 0.95 * fs * span_s, f"{n} samples")

    # A3 rate, A4 gaps, from device timestamps
    if len(ax) > 2 and span_s > 0:
        rate = (len(ax) - 1) / span_s
        err = abs(rate - fs) / fs
        rep.check("A3", f"measured rate within {C.RATE_TOLERANCE:.0%} of declared fs", err <= C.RATE_TOLERANCE,
                  f"{rate:.2f} Hz vs {fs:g} Hz ({err:.1%})")
        dts = [b.t_ms - a.t_ms for a, b in zip(ax, ax[1:])]
        limit = 2000 / fs + 2
        rep.check("A4", "no sample gap > 2 periods", max(dts) <= limit, f"max dt {max(dts)} ms, limit {limit:.0f} ms")
        rep.check("A4", "timestamps strictly increase", min(dts) > 0, f"min dt {min(dts)} ms")

    # S5 heartbeat
    stats = tags(items, "STAT")
    expected = int(seconds // (C.STAT_PERIOD_MS / 1000)) - 1
    rep.check("S5", f"#STAT every {C.STAT_PERIOD_MS // 1000} s", len(stats) >= expected, f"{len(stats)} seen, need >= {expected}")
    if stats:
        missing = [k for k in C.STAT_KEYS if k not in stats[-1].kv]
        rep.check("S5", "#STAT has " + " ".join(C.STAT_KEYS), not missing, f"missing {missing}" if missing else "")
        st_t = [s.t_ms for s in stats if s.t_ms is not None]
        ivs = [b - a for a, b in zip(st_t, st_t[1:])]
        if ivs:
            bad_iv = [iv for iv in ivs if abs(iv - C.STAT_PERIOD_MS) > C.STAT_TOLERANCE_MS]
            rep.check("S5", f"#STAT interval {C.STAT_PERIOD_MS} +/- {C.STAT_TOLERANCE_MS} ms", not bad_iv, f"intervals {ivs}")
        drops = stat_ints(stats, "drop")
        if len(drops) >= 2:
            rep.check("A4", "drop counter does not increase", drops[-1] == drops[0], f"{drops[0]} -> {drops[-1]}")
        leds = stat_ints(stats, "led")
        if len(leds) >= 2:
            rep.check("L6", "LED timer keeps stepping (#STAT led= rises)", leds[-1] > leds[0], f"{leds[0]} -> {leds[-1]}")
        clips = stat_ints(stats, "clip")
        if len(clips) >= 2:
            rep.check("A7", "no clipping at rest", clips[-1] == clips[0], f"{clips[0]} -> {clips[-1]}")

    # A7 ranges
    if info:
        try:
            ar, gr = float(info.kv.get("arange", 0)), float(info.kv.get("grange", 0))
        except ValueError:
            ar = gr = 0
        rep.check("A7", f"ranges >= +/-{C.MIN_ARANGE_G} g and +/-{C.MIN_GRANGE_DPS} dps", ar >= C.MIN_ARANGE_G and gr >= C.MIN_GRANGE_DPS,
                  f"{ar:g} g, {gr:g} dps")

    # A5 at-rest physics
    amag = [t.value for t in series(items, "amag")]
    gmag = [t.value for t in series(items, "gmag")]
    if len(amag) > 10:
        m, sd = statistics.fmean(amag), statistics.pstdev(amag)
        lo, hi = C.REST_AMAG_MEAN
        rep.check("A5", f"|a| at rest {lo}..{hi} g", lo <= m <= hi, f"mean {m:.3f} g")
        rep.check("A5", f"|a| noise std < {C.REST_AMAG_STD_MAX} g", sd < C.REST_AMAG_STD_MAX, f"std {sd:.4f} g")
        rep.check("A5", "|a| equals sqrt(ax^2+ay^2+az^2)", _amag_consistent(items))
        az = statistics.fmean(t.value for t in series(items, "az"))
        rep.check("A6", "board flat face-up reads az ~ +1 g", az > 0.9, f"mean az {az:.3f} g", level="SHOULD")
    if len(gmag) > 10:
        g = statistics.fmean(gmag)
        rep.check("A5", f"gyro |w| at rest < {C.REST_GMAG_MEAN_MAX} dps (bias removed)", g < C.REST_GMAG_MEAN_MAX, f"mean {g:.2f} dps")

    if stage == "full":
        _check_features(rep, items, info, fs, span_s)
    return rep


def _amag_consistent(items) -> bool:
    by_t: dict[int, dict[str, float]] = {}
    for it in items:
        if isinstance(it, C.Tele) and it.name in ("ax", "ay", "az", "amag"):
            by_t.setdefault(it.t_ms, {})[it.name] = it.value
    rows = [r for r in by_t.values() if len(r) == 4][:200]
    if not rows:
        return False
    return all(abs(math.sqrt(r["ax"] ** 2 + r["ay"] ** 2 + r["az"] ** 2) - r["amag"]) < 0.01 for r in rows)


def _check_features(rep: C.Report, items, info, fs: float, span_s: float) -> None:
    try:
        win, hop = float(info.kv["win"]), float(info.kv["hop"])
    except (KeyError, ValueError, AttributeError):
        win = hop = 0.0
    rep.check("D1", f"window {C.WINDOW_S_MIN}-{C.WINDOW_S_MAX} s", C.WINDOW_S_MIN <= win / fs <= C.WINDOW_S_MAX, f"win={win:g} samples")
    rep.check("D1", f"hop 0 < hop <= {C.HOP_S_MAX} s", 0 < hop / fs <= C.HOP_S_MAX, f"hop={hop:g} samples")
    if hop > 0:
        expect = span_s * fs / hop
        for ch in C.FEATURE_CHANNELS:
            n = len(series(items, ch))
            rep.check("D1", f"feature >{ch} once per hop", n >= 0.8 * expect - 1, f"{n} seen, ~{expect:.0f} expected")
    states = {int(t.value) for t in series(items, "state")}
    rep.check("D2", "state stays MONITOR (0) at rest", states <= {0}, f"states {sorted(states)}")
    evts = tags(items, "EVT") + tags(items, "PRE")
    rep.check("D2", "no #PRE / #EVT at rest", not evts, evts[0].raw if evts else "")


# ---------------------------------------------------------------- dump


def check_dump(sess: Session) -> C.Report:
    rep = C.Report("Test command, event snapshot and dump")
    mark = sess.mark()
    sess.send("i")
    info = sess.wait_tag("INFO", 3, mark)
    fs = float(info.kv.get("fs", 0)) if info else 0
    rep.check("S7", "'i' answers #INFO within 3 s", info is not None)
    if not fs:
        return rep

    # The snapshot must hold a full window, so wait for >= 11 s of uptime.
    stat = sess.wait_tag("STAT", 15, mark, pred=lambda t: t.kv.get("up", "0").isdigit() and int(t.kv["up"]) >= 11)
    rep.check("A8", "board up >= 11 s so the ring buffer is full", stat is not None)

    mark = sess.mark()
    t0 = time.monotonic()
    sess.send("t")
    test = sess.wait_tag("TEST", 2, mark)
    rep.check("S7", "'t' answers #TEST within 1 s", test is not None and test.host_t - t0 <= 1.0,
              f"{(test.host_t - t0):.2f} s" if test else "no #TEST")

    mark = sess.mark()
    sess.send("d")
    head = sess.wait_tag("DUMP", 2, mark)
    rep.check("S8", "'d' answers #DUMP id n fs", head is not None and {"id", "n", "fs"} <= head.kv.keys(), head.raw if head else "")
    if not head:
        return rep
    end = sess.wait_tag("END", 15, mark)
    rep.check("S8", "#END within 15 s", end is not None)
    items = sess.since(mark)
    rows = [it for it in items if isinstance(it, C.Text) and C.DUMP_ROW_RE.match(it.text)]
    n = int(head.kv.get("n", -1))
    rep.check("S8", "row count equals n", len(rows) == n, f"{len(rows)} rows, n={n}")
    rep.check("A8", f"snapshot holds >= {C.SNAPSHOT_SECONDS} s", n >= C.SNAPSHOT_SECONDS * fs - 1, f"n={n} at fs={fs:g}")
    if test:
        rep.check("A9", "dump id is the test id (snapshot frozen at the event)", head.kv.get("id") == test.kv.get("id"),
                  f"dump id {head.kv.get('id')}, test id {test.kv.get('id')}")
    if rows:
        az = statistics.fmean(float(r.text.split(",")[2]) for r in rows)
        rep.check("A9", "dumped data is physical units (board flat: az ~ +1 g)", 0.8 < abs(az) < 1.2, f"mean az {az:.3f}", level="SHOULD")
    tele_during = len(series(items, "ax"))
    rep.check("A9", "telemetry keeps flowing during the dump", tele_during > 0, f"{tele_during} samples during dump",
              level="SHOULD")
    stats = tags(sess.since(mark), "STAT")
    drops = stat_ints(stats, "drop")
    if len(drops) >= 2:
        rep.check("A9", "dump does not drop samples", drops[-1] == drops[0], f"{drops[0]} -> {drops[-1]}", level="SHOULD")
    return rep


def check_fault(sess: Session) -> C.Report:
    """A1 at runtime: cut the IMU supply ('f') and require detection, recovery and resumed data."""
    rep = C.Report("IMU fault: stall detection and recovery")
    mark = sess.mark()
    sess.send("i")
    info = sess.wait_tag("INFO", 3, mark)
    fs = float(info.kv.get("fs", 0)) if info else 0
    rep.check("S7", "'i' answers #INFO within 3 s", info is not None)
    if not fs:
        return rep

    mark = sess.mark()
    t0 = time.monotonic()
    sess.send("f")
    cmd = sess.wait_tag("CMD", 2, mark, pred=lambda t: t.kv.get("cmd") == "IMUOFF")
    rep.check("S7", "'f' answers #CMD cmd=IMUOFF", cmd is not None)
    fault = sess.wait_tag("FAULT", 4, mark)
    rep.check("A1", "stall reported as #FAULT within 3 s", fault is not None and fault.host_t - t0 <= 3.0,
              f"{fault.raw} after {fault.host_t - t0:.1f} s" if fault else "no #FAULT: detection stopped silently")
    recovered = sess.wait_tag("IMU", 10, mark, pred=lambda t: "recovered" in t.raw)
    rep.check("A1", "IMU recovered (#IMU recovered) within 8 s", recovered is not None and recovered.host_t - t0 <= 8.0,
              f"after {recovered.host_t - t0:.1f} s" if recovered else "still down")
    if fault and recovered:
        gap = [it for it in sess.since(mark) if isinstance(it, C.Tele) and it.name == "ax" and fault.host_t < it.host_t < recovered.host_t - 0.05]
        rep.check("A1", "no samples while the IMU is off", not gap, f"{len(gap)} samples", level="SHOULD")
    if not recovered:
        return rep

    after = sess.mark()
    time.sleep(3)
    ax = series(sess.since(after), "ax")
    span = (ax[-1].t_ms - ax[0].t_ms) / 1000 if len(ax) > 1 else 0
    rate = (len(ax) - 1) / span if span else 0
    rep.check("A1", "samples resume at the declared rate", span > 2 and abs(rate - fs) / fs < 0.05,
              f"{rate:.1f} Hz over {span:.1f} s (fs {fs:g})")
    stat = sess.wait_tag("STAT", 6, after)
    rep.check("A1", "#STAT state leaves FAULT (4) after recovery", stat is not None and stat.kv.get("state") != "4",
              stat.raw if stat else "no #STAT")
    return rep


# ---------------------------------------------------------------- scenarios

# (instruction, seconds, motion) - motion marks the step whose onset/offset is measured.
SCENARIOS: dict[str, dict] = {
    "rest": dict(level="MUST", expect=0, steps=[("Lay the board flat and still on the table.", 60, False)]),
    "desk": dict(level="MUST", expect=0, steps=[("Wear it. Type, write and use your phone normally.", 60, False)]),
    "walk": dict(level="MUST", expect=0, steps=[("Wear it. Walk around normally, arms swinging.", 60, False)]),
    "impacts": dict(level="MUST", expect=0, steps=[("Wear it. Every ~5 s slap the table hard once (about 6 slaps).", 30, False)]),
    "short_shake": dict(level="MUST", expect=0, steps=[
        ("Wear it. Hold still.", 10, False),
        ("SHAKE the wrist vigorously now, then stop when told.", 5, True),
        ("STOP. Hold still.", 25, False)]),
    "seizure": dict(level="MUST", expect=1, steps=[
        ("Wear it. Rest the arm still.", 10, False),
        ("CONVULSE: rhythmic, vigorous whole-arm jerking (~3-5 per second). Keep going.", 30, True),
        ("STOP. Lie still (post-ictal).", 30, False)]),
    "tonic_clonic": dict(level="SHOULD", expect=1, steps=[
        ("Wear it. Rest the arm still.", 10, False),
        ("TONIC: stiffen the whole arm rigidly with a fine tremor.", 8, False),
        ("CLONIC: rhythmic, vigorous whole-arm jerking (~3-5 per second).", 30, True),
        ("STOP. Lie still.", 30, False)]),
    "run": dict(level="SHOULD", expect=0, steps=[("Wear it. Run or jog in place.", 60, False)]),
    "brush": dict(level="SHOULD", expect=0, steps=[("Wear it on the brushing hand. Brush your teeth.", 60, False)]),
    "cancel": dict(level="SHOULD", expect=0, cancel=True, steps=[
        ("Wear it. Rest the arm still.", 10, False),
        ("CONVULSE until the red LED blinks; the script cancels the pre-alert.", 30, True),
        ("STOP. Hold still.", 20, False)]),
}


def list_scenarios() -> None:
    print(f"{'name':<13} {'level':<7} {'events':<7} duration  steps")
    for name, sc in SCENARIOS.items():
        dur = sum(s[1] for s in sc["steps"])
        print(f"{name:<13} {sc['level']:<7} {sc['expect']:<7} {dur:>4} s    " + " | ".join(s[0] for s in sc["steps"]))


def wait_until_monitoring(sess: Session, timeout: float = 90) -> bool:
    """A scenario must start in MONITOR. After an earlier event the board stays in COOLDOWN until it
    has seen 30 s of stillness, and jerking then resumes that event (#RES) instead of raising a new
    #EVT, so the run would fail for a reason that has nothing to do with detection."""
    mark = sess.mark()
    t0 = time.monotonic()
    states = []
    while not states and time.monotonic() - t0 < 6:  # state comes once per second once the window is full
        time.sleep(0.5)
        states = series(sess.since(mark), "state")
    if not states:
        return True  # no detector on this firmware (imu_bringup): nothing to wait for
    if states[-1].value == 0:
        return True
    print(f"\n  The board is still in state {states[-1].value:.0f} ({C.STATES.get(int(states[-1].value), '?')}) "
          "from an earlier event.\n  Hold your arm STILL until it re-arms (about 30 s)...", flush=True)
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        time.sleep(1)
        states = series(sess.since(mark), "state")
        if states and states[-1].value == 0:
            print("  Re-armed (MONITOR). Starting.", flush=True)
            return True
    return False


def run_scenario(sess: Session, name: str, prompt: bool) -> C.Report:
    sc = SCENARIOS[name]
    level = sc["level"]
    rep = C.Report(f"Scenario '{name}' ({level}, expect {sc['expect']} event(s))")

    print(f"\nScenario '{name}'. Log: {sess.log_path}")
    for i, (text, secs, _) in enumerate(sc["steps"], 1):
        print(f"  step {i}: {text} ({secs} s)")
    if prompt:
        input("Press Enter when ready...")
    if not wait_until_monitoring(sess):
        rep.check("D", "board in MONITOR (state 0) at the start", False,
                  "still in an earlier event's alarm or cooldown after 90 s; hold still and run again", level=level)
        return rep
    if prompt:
        for n in (3, 2, 1):
            print(f"  {n}...", flush=True)
            time.sleep(1)

    mark = sess.mark()
    sess.send("i")
    windows = []  # (host_start, host_end, motion)
    cancelled = False
    for i, (text, secs, motion) in enumerate(sc["steps"], 1):
        # Banner and terminal bell on every step change, so a wearer watching their arm still notices.
        bar = "=" * 72
        print(f"\a\n{bar}\n  STEP {i} of {len(sc['steps'])}: {text}\n{bar}", flush=True)
        start = time.monotonic()
        while (left := secs - (time.monotonic() - start)) > 0:
            print(f"\r    {left:4.0f} s left ", end="", flush=True)
            if sc.get("cancel") and motion and not cancelled and sess.find_tag("PRE", mark):
                sess.send("c")
                cancelled = True
                print("\n    #PRE seen -> sent 'c' (cancel)", flush=True)
            time.sleep(0.25)
        windows.append((start, time.monotonic(), motion))
    print("\n")
    time.sleep(1)
    items = sess.since(mark)

    evts, pres, clrs = tags(items, "EVT"), tags(items, "PRE"), tags(items, "CLR")
    faults = tags(items, "FAULT")
    rep.check("D", "no #FAULT during the run", not faults, faults[0].raw if faults else "", level=level)
    rep.check("D", f"exactly {sc['expect']} #EVT", len(evts) == sc["expect"], f"{len(evts)} seen", level=level)
    if sc["expect"] == 0 and not sc.get("cancel"):
        rep.check("D", "no #PRE either (no nuisance pre-alerts)", not pres, f"{len(pres)} seen", level="SHOULD")

    motion_win = next(((a, b) for a, b, m in windows if m), None)
    amag = series(items, "amag")
    if motion_win and amag:
        a, b = motion_win
        vig = [t for t in amag if a - 1 <= t.host_t <= b + 2 and abs(t.value - 1) > C.ONSET_DEVIATION_G]
        if not vig:
            rep.check("D", "vigorous motion detected in the motion step", False,
                      f"|amag-1| never exceeded {C.ONSET_DEVIATION_G} g - shake harder", level=level)
        else:
            onset, offset = vig[0].t_ms, vig[-1].t_ms
            print(f"motion onset t={onset} ms, offset t={offset} ms ({(offset - onset) / 1000:.1f} s)")
            if sc["expect"] >= 1 and evts:
                lat = (evts[0].t_ms - onset) / 1000
                rep.check("D", f"#EVT within {C.DETECT_LATENCY_MAX_S:.0f} s of onset", 0 < lat <= C.DETECT_LATENCY_MAX_S,
                          f"latency {lat:.1f} s", level=level)
                rep.check("D", "#PRE precedes #EVT (two-stage alert)", bool(pres) and pres[0].t_ms <= evts[0].t_ms,
                          "", level="SHOULD")
                after = [c for c in clrs if c.t_ms and c.t_ms > offset]
                rep.check("D", f"#CLR within {C.CLEAR_AFTER_OFFSET_MAX_S:.0f} s after motion stops",
                          bool(after) and (after[0].t_ms - offset) / 1000 <= C.CLEAR_AFTER_OFFSET_MAX_S,
                          f"{(after[0].t_ms - offset) / 1000:.1f} s" if after else "no #CLR", level="SHOULD")
                ids = {e.kv.get("id") for e in evts}
                rep.check("D", "one event id per episode (cooldown/hysteresis)", len(ids) == len(evts) == sc["expect"],
                          f"ids {sorted(ids)}", level=level)
            if sc.get("cancel"):
                cans = tags(items, "CAN")
                rep.check("D", "#PRE was raised", bool(pres), level=level)
                rep.check("D", "#CAN acknowledged the cancel", bool(cans), level=level)
    if sc["expect"] >= 1 and evts:
        conf = evts[0].kv.get("conf", "")
        rep.check("S6", "#EVT carries id t conf dur", {"id", "conf", "dur"} <= evts[0].kv.keys(), evts[0].raw, level=level)
        rep.check("S6", "conf is 0-100", conf.isdigit() and 0 <= int(conf) <= 100, f"conf={conf}", level=level)
    return rep


# ---------------------------------------------------------------- main


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: auto-detect the XIAO)")
    ap.add_argument("--log-dir", type=Path, default=LOG_DIR, help="where run logs go (default: tests/logs)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("ports")
    c = sub.add_parser("contract")
    c.add_argument("--stage", choices=["imu", "full"], default="full",
                   help="imu: raw acquisition only (imu_bringup); full: also features and detection state")
    c.add_argument("--seconds", type=float, default=15)
    sub.add_parser("dump")
    sub.add_parser("fault", help="cut the IMU supply and check stall detection and recovery (A1)")
    s = sub.add_parser("scenario")
    s.add_argument("name", nargs="?", choices=list(SCENARIOS))
    s.add_argument("--list", action="store_true")
    s.add_argument("--no-prompt", action="store_true", help="start immediately (used by selftest)")
    args = ap.parse_args()

    if args.cmd == "ports":
        for p in list_ports.comports():
            tag = "  <- XIAO" if p.vid == XIAO_VID else ""
            print(f"{p.device}  {p.description}  vid={p.vid and hex(p.vid)} pid={p.pid and hex(p.pid)}{tag}")
        return 0
    if args.cmd == "scenario" and (args.list or not args.name):
        list_scenarios()
        return 0

    port = args.port or auto_port()
    log_name = args.name if args.cmd == "scenario" else args.cmd
    sess = Session(port, log_name=log_name, log_dir=args.log_dir)
    try:
        time.sleep(0.3)
        if args.cmd == "contract":
            rep = check_contract(sess, args.seconds, args.stage)
        elif args.cmd == "dump":
            rep = check_dump(sess)
        elif args.cmd == "fault":
            rep = check_fault(sess)
        else:
            rep = run_scenario(sess, args.name, prompt=not args.no_prompt)
    finally:
        sess.close()
    rep.print()
    print(f"log: {sess.log_path}")
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
