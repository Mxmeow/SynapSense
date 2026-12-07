#!/usr/bin/env python3
"""Reproduces the tables in REQUIREMENTS.md sections 4.4 and 4.5 from the wrist recordings.

  tests/.venv/bin/python tests/analyze_recordings.py

1. Synthetic: which way of combining x, y, z recovers a 4 Hz swing in every direction.
2. Recordings: dominant frequency of each combination during the seconds of strong motion.
3. The periodicity-detection branch's detector (ported from its src/main.cpp) replayed on the
   same recordings, next to the outcome this branch's detector gives in test_recorded.

Input: firmware/test/fixtures/*.csv (made by make_fixtures.py). Needs numpy.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

FIX = Path(__file__).resolve().parent.parent / "firmware" / "test" / "fixtures"
N = 256  # the detector's window


def load(name: str) -> tuple[np.ndarray, float, int]:
    path = FIX / f"{name}.csv"
    header = path.open().readline()
    fs = float(header.split("fs=")[1].split()[0])
    start = int(header.split("start=")[1].split()[0])
    return np.loadtxt(path, delimiter=",", comments="#"), fs, start


def power(signal: np.ndarray, fs: float) -> tuple[np.ndarray, np.ndarray]:
    s = signal - signal.mean()
    return np.fft.rfftfreq(len(s), 1 / fs), np.abs(np.fft.rfft(s * np.hanning(len(s)))) ** 2


def peak_hz(f: np.ndarray, p: np.ndarray, lo: float = 0.5, hi: float = 12.0) -> float:
    i = int(np.argmax(np.where((f >= lo) & (f <= hi), p, -1)))
    d = 0.0
    if 0 < i < len(p) - 1 and (den := p[i - 1] - 2 * p[i] + p[i + 1]) != 0:
        d = 0.5 * (p[i - 1] - p[i + 1]) / den
    return (i + d) * (f[1] - f[0])


# Ways to turn a window of accelerometer samples (N x 3) into signals whose powers are summed.
COMBINATIONS = {
    "one axis (x)": lambda a: [a[:, 0]],
    "|a| raw": lambda a: [np.linalg.norm(a, axis=1)],
    "|a - mean|": lambda a: [np.linalg.norm(a - a.mean(0), axis=1)],
    "vector": lambda a: [a[:, 0], a[:, 1], a[:, 2]],
}


def dominant(name: str, acc: np.ndarray, fs: float) -> float:
    total = None
    for sig in COMBINATIONS[name](acc):
        f, p = power(sig, fs)
        total = p if total is None else total + p
    return peak_hz(f, total)


def synthetic() -> None:
    fs = 54.03
    t = np.arange(N) / fs
    rng = np.random.default_rng(1)
    print("1. A 4.0 Hz, 1 g swing on top of 1 g gravity (along z): dominant frequency")
    print(f"   {'swing direction':22}" + "".join(f"{c:>14}" for c in COMBINATIONS))
    for label, d in (("along gravity", (0, 0, 1)), ("perpendicular (x)", (1, 0, 0)),
                     ("45 degrees x-z", (0.7071, 0, 0.7071)), ("along y", (0, 1, 0))):
        acc = np.outer(np.sin(2 * np.pi * 4.0 * t), d) + [0, 0, 1] + rng.normal(0, 0.01, (N, 3))
        print(f"   {label:22}" + "".join(f"{dominant(c, acc, fs):11.2f} Hz" for c in COMBINATIONS))


def strong_windows(x: np.ndarray, fs: float):
    hop = int(round(fs))
    for end in range(N, len(x) + 1, hop):
        w = x[end - N:end]
        last = w[-hop:]
        arms = np.sqrt(((last[:, :3] - last[:, :3].mean(0)) ** 2).sum(1).mean())
        grms = np.sqrt((last[:, 3:] ** 2).sum(1).mean())
        if arms >= 0.6 and grms >= 250:
            yield w


def recordings() -> None:
    print("\n2. Wrist recordings, seconds passing the intensity gates: median dominant frequency")
    print(f"   {'recording':16}{'seconds':>8}" + "".join(f"{c:>14}" for c in COMBINATIONS))
    for name in ("seizure", "seizure_2", "tonic_clonic", "run", "run_2", "brush", "brush_vigorous"):
        x, fs, _ = load(name)
        ws = list(strong_windows(x, fs))
        if not ws:
            continue
        cells = "".join(f"{np.median([dominant(c, w[:, :3], fs) for w in ws]):11.2f} Hz" for c in COMBINATIONS)
        print(f"   {name:16}{len(ws):8}{cells}")


def periodicity_branch(x: np.ndarray, fs: float, start: int) -> list[float]:
    """Port of CheckForSeizures()/Autocorrelate() at origin/periodicity-detection 4bf8f23."""
    hist, smooth, rate = 250, 5, 50
    lmin, lmax = int(rate / 7.0), int(rate / 2.0)

    def autocorr(s: np.ndarray, min_var: float) -> float:
        d = s - s.mean(0)
        r0 = (d ** 2).sum()
        if r0 / hist < min_var:
            return 0.0
        return max(((d[:-lag] * d[lag:]).sum() / (hist - lag)) / (r0 / hist) for lag in range(lmin, lmax + 1))

    sm = np.array([x[max(0, i - smooth + 1):i + 1].mean(0) for i in range(len(x))])
    persist, active, events, count = 0, False, [], 0
    for i in range(hist, len(x) + 1):
        h = x[i - hist:i]
        arms = np.sqrt(((h[:, :3] - h[:, :3].mean(0)) ** 2).sum(1).mean())
        grms = np.sqrt(((h[:, 3:] - h[:, 3:].mean(0)) ** 2).sum(1).mean())
        count += 1
        if count >= 25:
            count = 0
            ap, gp = autocorr(sm[i - hist:i, :3], 1e-4), autocorr(sm[i - hist:i, 3:], 1.0)
            na, ng = arms / 0.5, grms / 60
            combined = (na * ap + ng * gp) / (na + ng) if na + ng > 0 else 0
            hit = (arms >= 0.5 and ap >= 0.5) or (grms >= 60 and gp >= 0.5) or (na + ng >= 1 and combined >= 0.5)
            persist = min(persist + 1, 4) if hit else 0
            if persist >= 4 and not active:
                active = True
                events.append(round((i - start) / fs, 1))
        if arms / 0.3 + grms / 30 < 1:
            active, persist = False, 0
    return events


# This branch's outcomes, as asserted or printed by firmware/test/test_recorded.
THIS_BRANCH = {"seizure": "1 at 22.0 s", "seizure_2": "1 at 22.0 s", "tonic_clonic": "1 at 29.9 s",
               "brush_vigorous": "1 at 9.5 s"}


def compare() -> None:
    print("\n3. Events per recording (times from the scenario start; negative = during the lead-in)")
    print(f"   {'recording':16}{'expected':>9}{'periodicity-detection':>34}{'detection-firmware':>22}")
    for name in ("seizure", "seizure_2", "tonic_clonic", "short_shake", "desk", "walk", "impacts",
                 "run", "run_2", "brush", "brush_vigorous"):
        x, fs, start = load(name)
        ev = periodicity_branch(x, fs, start)
        theirs = f"{len(ev)} at " + ", ".join(f"{e} s" for e in ev) if ev else "0"
        expected = 1 if name in ("seizure", "seizure_2", "tonic_clonic") else 0
        print(f"   {name:16}{expected:>9}{theirs:>34}{THIS_BRANCH.get(name, '0'):>22}")


if __name__ == "__main__":
    synthetic()
    recordings()
    compare()
