#!/usr/bin/env python3
"""Fake SynapSense on a pseudo-terminal, for testing the checkers without hardware.

Prints the pty path on the first stdout line, then streams the serial contract at real time.
Motion follows --motion, timed from the first 'i' command (check_serial.py sends one at start).

  --fault rate     stream at 46 Hz while declaring 52 Hz       -> A3 must fail
  --fault gap      skip 10 samples every 3 s                    -> A4 must fail
  --fault nochan   never send >gz                               -> S3 must fail
  --fault noinfo   never answer #INFO                           -> S2 must fail
  --fault drop     #STAT drop counter keeps rising              -> A4 must fail
  --fault double   raise two #EVT for one episode               -> D must fail
  --fault ledstuck #STAT led counter never moves (frozen LED timer) -> L6 must fail
  --fault norecover after 'f' the IMU never comes back            -> A1 must fail
  --fault nofault   after 'f' samples stop but no #FAULT is raised -> A1 must fail
  --fault cooldown  start in COOLDOWN from an earlier event (re-arms after 15 still s)
"""

from __future__ import annotations

import argparse
import math
import os
import random
import select
import sys
import time
import tty

SCRIPTS = {  # list of (start_s, end_s) windows of vigorous rhythmic motion
    "rest": [],
    "seizure": [(10, 40)],
    "short_shake": [(10, 15)],
}


class Sim:
    def __init__(self, args):
        self.a = args
        self.fs = 52
        self.win, self.hop = 208, 52  # 4 s window, 1 s hop
        self.t0 = time.monotonic()
        self.motion_t0: float | None = None
        self.n = 0
        self.amag_hist: list[float] = []
        self.state = 3 if args.fault == "cooldown" else 0
        self.hot_hops = 0
        self.cold_hops = 0
        self.evt_id = 0
        self.test_id = 0
        self.drop = 0
        self.led = 1
        self.dump: list[str] = []
        self.dump_id = 0
        self.ring: list[str] = []
        self.clock_ms = 0  # device clock, advanced per sample like millis() at data-ready
        self.imu_off_ms: int | None = None  # 'f': IMU supply cut at this device time
        self.imu_fault = False
        self.retries = 0

    def ms(self) -> int:
        return self.clock_ms

    def tag(self, name: str, body: str = "") -> str:
        return f"#{name} t={self.ms()}" + (f" {body}" if body else "") + "\n"

    def info(self) -> str:
        if self.a.fault == "noinfo":
            return ""
        win, hop = (self.win, self.hop) if self.a.stage == "full" else (0, 0)
        return self.tag("INFO", f"fw=sim-0.1 fs={self.fs} win={win} hop={hop} arange=16 grange=2000 who=0x6A")

    def moving(self) -> bool:
        if self.motion_t0 is None:
            return False
        el = time.monotonic() - self.motion_t0
        return any(a <= el < b for a, b in SCRIPTS[self.a.motion])

    def sample(self, t_ms: int) -> str:
        if self.moving():
            ph = 2 * math.pi * 4.0 * t_ms / 1000
            a = (2.0 * math.sin(ph), 0.5 * math.cos(ph), 1 + 0.8 * math.sin(ph))
            g = (300 * math.cos(ph), 80 * math.sin(ph), 40 * math.cos(ph))
        else:
            a = (random.gauss(0, 0.004), random.gauss(0, 0.004), 1 + random.gauss(0, 0.004))
            g = tuple(random.gauss(0, 0.15) for _ in range(3))
        amag = math.sqrt(sum(v * v for v in a))
        gmag = math.sqrt(sum(v * v for v in g))
        self.amag_hist.append(amag)
        self.ring.append(",".join(f"{v:.3f}" for v in a) + "," + ",".join(f"{v:.1f}" for v in g))
        self.ring = self.ring[-10 * self.fs:]
        names = ["ax", "ay", "az", "gx", "gy", "gz", "amag", "gmag"]
        vals = [*a, *g, amag, gmag]
        out = []
        for name, v in zip(names, vals):
            if self.a.fault == "nochan" and name == "gz":
                continue
            dec = 3 if name.startswith("a") else 1
            out.append(f">{name}:{t_ms}:{v:.{dec}f}\n")
        return "".join(out)

    def features(self, t_ms: int) -> str:
        w = self.amag_hist[-self.win:]
        m = sum(w) / len(w)
        var = sum((x - m) ** 2 for x in w) / len(w)
        p2p = max(w) - min(w)
        hot = var > 0.2
        self.hot_hops = self.hot_hops + 1 if hot else 0
        self.cold_hops = self.cold_hops + 1 if not hot else 0
        score = min(100, int(var * 100))
        out = ""
        if self.state == 0 and self.hot_hops >= 3:
            self.state = 1
            out += self.tag("PRE", "")
        if self.state == 1 and self.hot_hops >= 8:
            self.state = 2
            self.evt_id += 1
            self.dump_id = self.evt_id
            self.dump = list(self.ring)
            out += self.tag("EVT", f"id={self.evt_id} conf={max(score, 60)} dur=8")
        if self.a.fault == "double" and self.state == 2 and self.hot_hops == 12:
            self.evt_id += 1
            out += self.tag("EVT", f"id={self.evt_id} conf=80 dur=12")
        if self.state == 1 and not hot:
            self.state = 0
            out += self.tag("CAN", "reason=subsided")
        if self.state == 2 and self.cold_hops >= 5:
            self.state = 3
            out += self.tag("CLR", f"id={self.evt_id}")
        elif self.state == 3 and self.cold_hops >= 15:
            self.state = 0
        vals = dict(energy=var, p2p=p2p, domf=4.0 if hot else 0.0, rhythm=0.8 if hot else 0.1, score=score, state=self.state)
        return out + "".join(f">{k}:{t_ms}:{v:.3f}\n" for k, v in vals.items())

    def command(self, c: str) -> str:
        if c == "i":
            if self.motion_t0 is None:
                self.motion_t0 = time.monotonic()
            return self.info()
        if c == "t":
            self.test_id += 1
            self.dump_id, self.dump = self.test_id, list(self.ring)
            return self.tag("TEST", f"id={self.test_id}")
        if c == "d":
            if not self.dump:
                self.dump_id, self.dump = 0, list(self.ring)
            rows = "".join(r + "\n" for r in self.dump)
            return self.tag("DUMP", f"id={self.dump_id} n={len(self.dump)} fs={self.fs}") + rows + self.tag("END", f"id={self.dump_id}")
        if c == "f":
            self.imu_off_ms = self.clock_ms
            return self.tag("CMD", "cmd=IMUOFF src=usb")
        if c == "c" and self.state == 1:
            self.state = 0
            self.hot_hops = -1000  # stay quiet for the rest of this episode
            return self.tag("CAN", "reason=user")
        return self.tag("CMD", f"unknown={c}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--stage", choices=["imu", "full"], default="full")
    ap.add_argument("--motion", choices=list(SCRIPTS), default="rest")
    ap.add_argument("--fault", choices=["none", "rate", "gap", "nochan", "noinfo", "drop", "double", "ledstuck",
                                        "norecover", "nofault", "cooldown"], default="none")
    ap.add_argument("--seconds", type=float, default=600)
    args = ap.parse_args()

    master, slave = os.openpty()
    tty.setraw(slave)  # no echo, no CR/LF translation: behaves like a USB CDC port
    os.set_blocking(master, False)  # never block when the host stops reading
    print(os.ttyname(slave), flush=True)
    pending = b""

    sim = Sim(args)
    rate = 46 if args.fault == "rate" else sim.fs
    period = 1 / rate
    next_t = time.monotonic()
    last_stat = 0
    pending += sim.info().encode()
    while time.monotonic() - sim.t0 < args.seconds:
        r, _, _ = select.select([master], [], [], max(0, next_t - time.monotonic()))
        out = ""
        if r:
            for ch in os.read(master, 256).decode(errors="ignore"):
                if ch.strip():
                    out += sim.command(ch)
        if time.monotonic() >= next_t:
            next_t += period
            # Stamp from the sample clock, not wall time: a descheduled simulator would otherwise
            # produce fake gaps and bursts that the checker (correctly) flags as A4 failures.
            t_ms = sim.clock_ms = round(sim.n * 1000 / rate)
            sim.n += 1
            imu_off = sim.imu_off_ms is not None
            if imu_off:
                # Firmware A1: stall noticed after 1 s, power-cycle retry 2 s later.
                off_for = t_ms - sim.imu_off_ms
                if off_for >= 1000 and not sim.imu_fault and args.fault != "nofault":
                    sim.imu_fault = True
                    out += sim.tag("FAULT", "code=IMU_STALL who=0x6A")
                if off_for >= 3050 and args.fault != "norecover":
                    sim.retries += 1
                    sim.imu_off_ms, sim.imu_fault, imu_off = None, False, False
                    out += sim.tag("IMU", f"recovered retries={sim.retries}") + sim.info()
            if not imu_off and not (args.fault == "gap" and sim.n % (3 * rate) < 10):
                out += sim.sample(t_ms)
                if args.stage == "full" and sim.n % sim.hop == 0 and len(sim.amag_hist) >= sim.win:
                    out += sim.features(t_ms)
            if t_ms - last_stat >= 5000:
                last_stat += 5000
                if args.fault == "drop":
                    sim.drop += 3
                if args.fault != "ledstuck":
                    sim.led += 2  # Monitor heartbeat: two steps per 5 s
                out += sim.tag("STAT", f"up={t_ms // 1000} state={4 if sim.imu_fault else sim.state} ble=0 sub=0 drop={sim.drop} clip=0 batt=-1 led={sim.led}")
        pending += out.encode()
        if pending:
            try:
                pending = pending[os.write(master, pending):]
            except BlockingIOError:
                pass
            if len(pending) > 1 << 20:  # host gone: drop, like a CDC device with no reader
                pending = b""


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, BrokenPipeError, OSError):
        pass
