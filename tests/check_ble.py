#!/usr/bin/env python3
"""Checks the SynapSense BLE contract (REQUIREMENTS.md B1-B10) from this computer.

The computer plays the phone's role (GATT central), so every BLE requirement except the
on-phone UI (B11, B12) is checked automatically. Takes about 75 s.

  check_ble.py                       full contract run against firmware that answers TEST
  check_ble.py --serial auto         also watch USB serial to confirm #CMD / #TEST / #ACK
  check_ble.py --live 120            then wait up to 120 s for a real EVT alert (shake the board)
  check_ble.py --scan                list nearby devices whose name contains "Synap"

macOS asks once to allow Bluetooth for the terminal app (System Settings > Privacy &
Security > Bluetooth). Disconnect the phone first: the XIAO accepts one central at a time.
Exit code is 0 only if every MUST check passed.
"""

from __future__ import annotations

import argparse
import asyncio
import contextlib
import io
import sys
import time
from pathlib import Path

from bleak import BleakClient, BleakScanner
from bleak.exc import BleakError

import synap_contract as C


class Inbox:
    """Collects notifications with their arrival time."""

    def __init__(self):
        self.items: list[tuple[float, str]] = []
        self.event = asyncio.Event()

    def handler(self, _char, data: bytearray) -> None:
        self.items.append((time.monotonic(), bytes(data).decode("utf-8", errors="replace")))
        self.event.set()

    async def wait_for(self, pred, timeout: float, since: int = 0) -> tuple[float, str] | None:
        end = time.monotonic() + timeout
        while True:
            for item in self.items[since:]:
                if pred(item[1]):
                    return item
            left = end - time.monotonic()
            if left <= 0:
                return None
            self.event.clear()
            try:
                await asyncio.wait_for(self.event.wait(), left)
            except asyncio.TimeoutError:
                pass


async def find(name: str, timeout: float):
    """Returns (device, advertisement) or (None, None). The filter keeps the matching adv,
    since find_device_by_filter only returns the device."""
    seen = {}

    def match(d, adv) -> bool:
        if (adv.local_name or d.name) == name:
            seen["adv"] = adv
            return True
        return False

    dev = await BleakScanner.find_device_by_filter(match, timeout=timeout)
    return (dev, seen["adv"]) if dev else (None, None)


async def scan_only() -> None:
    devices = await BleakScanner.discover(timeout=8.0, return_adv=True)
    hits = [(d, a) for d, a in devices.values() if "synap" in ((a.local_name or d.name or "").lower())]
    for d, a in hits:
        print(f"{a.local_name or d.name}  {d.address}  rssi={a.rssi}  services={a.service_uuids}")
    if not hits:
        print(f"No 'Synap*' device among {len(devices)} advertisers.")


class Connector:
    """Scans and connects with one retry. In a crowded 2.4 GHz environment about 1 in 30
    connection setups is lost to a supervision timeout (device logs reason 0x08) before
    service discovery finishes; a phone simply retries. Retries are counted and reported."""

    def __init__(self, name: str):
        self.name = name
        self.retries: list[str] = []

    async def connect(self, scan_timeout: float) -> BleakClient | None:
        for attempt in range(2):
            dev, _ = await find(self.name, scan_timeout)
            if dev is None:
                return None
            client = BleakClient(dev, timeout=20)
            try:
                await client.connect()
                return client
            except (BleakError, asyncio.TimeoutError) as e:
                self.retries.append(f"{type(e).__name__}: {e}")
                await asyncio.sleep(1)
        return None


def why_not_advertising(serial_lines: list[str]) -> str:
    """The board stops advertising while a central is connected; #STAT ble=1 shows that."""
    stats = [l for l in serial_lines if l.startswith("#STAT")]
    if not stats:
        return ("a connected phone stops the board advertising: disconnect nRF Connect "
                "(run with --serial auto to confirm from the board)")
    if " ble=1" in stats[-1]:
        return "the board reports ble=1: another central (your phone?) is connected; disconnect it"
    return "the board reports ble=0, so it should be advertising: check Bluetooth is on and the board is near"


def read_text(data: bytearray) -> str:
    return bytes(data).decode("utf-8", errors="replace")


async def run(args) -> C.Report:
    rep = C.Report(f"BLE contract vs '{args.name}'")
    serial_lines: list[str] = []
    ser_task = None
    if args.serial:
        ser_task = asyncio.create_task(watch_serial(args.serial, serial_lines, args.raw))

    t0 = time.monotonic()
    dev, adv = await find(args.name, args.scan_timeout)
    rep.check("B1", f"advertising as '{args.name}'", dev is not None, f"found in {time.monotonic() - t0:.1f} s" if dev else
              f"not seen in {args.scan_timeout:.0f} s; {why_not_advertising(serial_lines)}")
    if not dev:
        if ser_task:
            ser_task.cancel()
        return rep
    rep.check("B1", "service UUID in advertising data", C.SERVICE_UUID in [u.lower() for u in adv.service_uuids],
              f"adv services {adv.service_uuids}")
    rep.check("B1", "RSSI readable", adv.rssi is not None, f"rssi {adv.rssi} dBm", level="SHOULD")

    last_alert = None
    conn = Connector(args.name)
    cl = await conn.connect(args.scan_timeout)
    rep.check("B2", "connects without pairing", cl is not None and cl.is_connected)
    if cl is None:
        return rep
    async with cl:
        svcs = cl.services
        svc = svcs.get_service(C.SERVICE_UUID)
        rep.check("B3", "custom SynapSense service present", svc is not None)
        if svc is None:
            return rep
        want = {C.ALERT_UUID: ({"read", "notify"}, "Alert"), C.STATUS_UUID: ({"read", "notify"}, "Status"),
                C.CONTROL_UUID: ({"read", "write"}, "Control")}
        for uuid, (props, label) in want.items():
            ch = svc.get_characteristic(uuid)
            have = set(ch.properties) if ch else set()
            rep.check("B3", f"{label} characteristic has {sorted(props)}", ch is not None and props <= have,
                      f"props {sorted(have)}" if ch else "missing")
            if ch:
                desc = next((d for d in ch.descriptors if d.uuid.lower() == C.USER_DESCRIPTION_UUID), None)
                try:
                    text = read_text(await cl.read_gatt_descriptor(desc.handle)) if desc else "none"
                except BleakError as e:
                    text = f"unreadable: {e}"
                rep.check("B3", f"{label} has readable user description '{label}'", text == label, text, level="SHOULD")
        rep.check("B3", "Battery Service 0x180F", svcs.get_service(C.BATTERY_SERVICE_UUID) is not None, level="SHOULD")
        rep.check("B3", "Device Information Service 0x180A", svcs.get_service(C.DEVICE_INFO_SERVICE_UUID) is not None,
                  level="SHOULD")

        alert0 = read_text(await cl.read_gatt_char(C.ALERT_UUID))
        status0 = read_text(await cl.read_gatt_char(C.STATUS_UUID))
        rep.check("B4", "ALERT read matches TYPE,id,conf,t_s", bool(C.ALERT_RE.match(alert0)), repr(alert0))
        rep.check("B4", "STATUS read matches ST,state,batt,up_s", bool(C.STATUS_RE.match(status0)), repr(status0))

        alerts, statuses = Inbox(), Inbox()
        await cl.start_notify(C.ALERT_UUID, alerts.handler)
        await cl.start_notify(C.STATUS_UUID, statuses.handler)
        sub_t = time.monotonic()

        # B5: TEST round trips
        lats, ids, bad_len = [], [], []
        for _ in range(5):
            mark = len(alerts.items)
            t = time.monotonic()
            await cl.write_gatt_char(C.CONTROL_UUID, b"TEST", response=True)
            got = await alerts.wait_for(lambda s: s.startswith("TST,"), C.ALERT_LATENCY_MAX_S + 1, mark)
            if got:
                lats.append(got[0] - t)
                m = C.ALERT_RE.match(got[1])
                ids.append(int(m.group(2)) if m else -1)
                if len(got[1].encode()) > C.MAX_PAYLOAD:
                    bad_len.append(got[1])
                last_alert = got[1]
            await asyncio.sleep(0.3)
        rep.check("B5", "5/5 TEST writes produce a TST notification", len(lats) == 5, f"{len(lats)}/5")
        if lats:
            rep.check("B5", f"alert latency <= {C.ALERT_LATENCY_MAX_S:.0f} s", max(lats) <= C.ALERT_LATENCY_MAX_S,
                      f"max {max(lats) * 1000:.0f} ms, mean {sum(lats) / len(lats) * 1000:.0f} ms")
        rep.check("B4", "TST payloads valid and <= 20 bytes", -1 not in ids and not bad_len, f"ids {ids}")
        rep.check("B4", "alert id increments", ids == sorted(set(ids)), f"ids {ids}")

        # B9: control robustness. Mark first so only the TST caused by 'test' can match.
        mark = len(alerts.items)
        await cl.write_gatt_char(C.CONTROL_UUID, b"BOGUS", response=True)
        await cl.write_gatt_char(C.CONTROL_UUID, b"ACK", response=True)
        await cl.write_gatt_char(C.CONTROL_UUID, b"test\r\n", response=True)
        got = await alerts.wait_for(lambda s: s.startswith("TST,"), 3, mark)
        rep.check("B9", "unknown command ignored; lower-case + CRLF 'test' still works", cl.is_connected and got is not None)
        if got:
            last_alert = got[1]

        # B6: heartbeat
        need = 2
        wait = need * C.BLE_STATUS_PERIOD_S + C.BLE_STATUS_TOLERANCE_S + 1 - (time.monotonic() - sub_t)
        print(f"waiting {max(wait, 0):.0f} s for STATUS heartbeats...", flush=True)
        await asyncio.sleep(max(wait, 0))
        st = statuses.items
        valid = all(C.STATUS_RE.match(s) for _, s in st)
        rep.check("B6", f"STATUS notified every {C.BLE_STATUS_PERIOD_S:.0f} s", len(st) >= need, f"{len(st)} received")
        rep.check("B6", "STATUS payloads valid", bool(st) and valid, repr(st[-1][1]) if st else "")
        ivs = [b[0] - a[0] for a, b in zip(st, st[1:])]
        if ivs:
            ok = all(abs(iv - C.BLE_STATUS_PERIOD_S) <= C.BLE_STATUS_TOLERANCE_S for iv in ivs)
            rep.check("B6", f"interval {C.BLE_STATUS_PERIOD_S:.0f} +/- {C.BLE_STATUS_TOLERANCE_S} s", ok,
                      ", ".join(f"{iv:.1f}" for iv in ivs))

        # B10: no unsolicited alerts while idle
        unsolicited = [s for _, s in alerts.items if not s.startswith("TST,")]
        rep.check("B10", "no EVT/PRE alerts while the board sits idle", not unsolicited, str(unsolicited[:3]), level="SHOULD")

    # B7 + B8: re-advertise, reconnect, stored alert readable
    cycles_ok = 0
    readv = []
    for i in range(3):
        t = time.monotonic()
        dev2, _ = await find(args.name, C.READVERTISE_MAX_S + 5)
        if not dev2:
            break
        readv.append(time.monotonic() - t)
        cl = await conn.connect(C.READVERTISE_MAX_S + 5)
        if cl is None:
            continue
        async with cl:
            if i == 0 and last_alert:
                stored = read_text(await cl.read_gatt_char(C.ALERT_UUID))
                rep.check("B7", "ALERT read after reconnect returns the last alert", stored == last_alert,
                          f"read {stored!r}, last {last_alert!r}")
            inbox = Inbox()
            await cl.start_notify(C.ALERT_UUID, inbox.handler)
            await cl.write_gatt_char(C.CONTROL_UUID, b"TEST", response=True)
            if await inbox.wait_for(lambda s: s.startswith("TST,"), 3):
                cycles_ok += 1
        await asyncio.sleep(0.5)
    rep.check("B8", "3 disconnect/reconnect cycles, alerts work each time", cycles_ok == 3, f"{cycles_ok}/3")
    if readv:
        rep.check("B8", f"re-advertising seen within {C.READVERTISE_MAX_S:.0f} s", max(readv) <= C.READVERTISE_MAX_S,
                  ", ".join(f"{r:.1f} s" for r in readv))

    rep.check("B8", "no connection setup needed a retry", not conn.retries,
              f"{len(conn.retries)} retried: {conn.retries[0]}" if conn.retries else "", level="SHOULD")

    if args.live:
        await live(args, rep, args.raw if args.serial else None)

    if ser_task:
        await asyncio.sleep(1)
        ser_task.cancel()
        joined = "\n".join(serial_lines)
        rep.check("B9", "serial shows '#CMD cmd=TEST src=ble'", "cmd=TEST src=ble" in joined)
        rep.check("B9", "serial shows #TEST for BLE-triggered tests", "#TEST" in joined)
        rep.check("B9", "serial shows #ACK after ACK write", "#ACK" in joined, level="SHOULD")
        rep.check("B9", "serial shows the unknown command was rejected", "unknown=BOGUS" in joined, level="SHOULD")
    return rep


def latest_features(raw: list[tuple[float, str]], since: float) -> dict[str, float]:
    """Most recent per-hop detector values (>name:t:value lines) received after `since`."""
    out: dict[str, float] = {}
    for host_t, line in reversed(raw):
        if host_t < since:
            break
        if line.startswith(">") and line.count(":") == 2:
            name, _, value = line[1:].split(":")
            if name in ("state", "arms", "grms", "rhythm", "domf") and name not in out:
                try:
                    out[name] = float(value)
                except ValueError:
                    pass
    return out


async def live(args, rep: C.Report, raw: list[tuple[float, str]] | None) -> None:
    cl = await Connector(args.name).connect(15)
    if cl is None:
        rep.check("B12", "connected for the live test", False)
        return
    async with cl:
        inbox = Inbox()
        await cl.start_notify(C.ALERT_UUID, inbox.handler)
        if raw is not None:
            # Like a scenario run, the live test must start in MONITOR: an earlier event's cooldown
            # would turn the jerking into a resumed event instead of a new EVT.
            await asyncio.sleep(2)
            f = latest_features(raw, time.monotonic() - 2)
            if f.get("state", 0) != 0:
                print("\nThe board is still in an earlier event's alarm or cooldown: hold STILL until it re-arms...", flush=True)
                t_wait = time.monotonic()
                while time.monotonic() - t_wait < 90 and latest_features(raw, time.monotonic() - 1.5).get("state", 0) != 0:
                    await asyncio.sleep(1)
        print("\a\n" + "=" * 64 + f"\n  LIVE: SHAKE NOW - fast, hard, 4-6 jerks/s - until EVT (up to {args.live:.0f} s)\n" + "=" * 64,
              flush=True)
        t = time.monotonic()
        got = None
        while got is None and time.monotonic() - t < args.live:
            got = await inbox.wait_for(lambda s: s.startswith("EVT,"), 1.0)
            if got is None and raw is not None:
                # One line a second: what the board sees, against each threshold the detector needs.
                f = latest_features(raw, time.monotonic() - 1.5)
                if f:
                    state = C.STATES.get(int(f.get("state", 0)), "?")
                    print(f"  {time.monotonic() - t:5.0f} s  {state:9}  strength {f.get('arms', 0):4.2f} g (>=0.6)  "
                          f"rotation {f.get('grms', 0):5.0f} dps (>=250)  rhythm {f.get('rhythm', 0):.2f} (>=0.4)  "
                          f"at {f.get('domf', 0):4.1f} Hz", flush=True)
        for _, s in inbox.items:
            print(f"  alert: {s}")
        rep.check("B12", "real detection delivered an EVT alert over BLE", got is not None,
                  f"{got[1]} after {got[0] - t:.1f} s" if got else "none")


async def watch_serial(port: str, out: list[str], raw: list[tuple[float, str]]) -> None:
    import serial
    from check_serial import auto_port

    ser = serial.Serial(auto_port() if port == "auto" else port, C.BAUD, timeout=0)
    buf = b""
    try:
        while True:
            buf += ser.read(4096)
            *lines, buf = buf.split(b"\n")
            now = time.monotonic()
            for l in lines:
                text = l.decode("ascii", errors="replace").strip()
                raw.append((now, text))  # everything, for the log and the live feedback
                if text.startswith("#"):
                    out.append(text)
            await asyncio.sleep(0.05)
    finally:
        ser.close()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--name", default=C.DEVICE_NAME)
    ap.add_argument("--scan-timeout", type=float, default=15)
    ap.add_argument("--serial", metavar="PORT", help="also read USB serial ('auto' to detect)")
    ap.add_argument("--live", type=float, metavar="SECONDS", help="after the contract, wait for a real EVT alert")
    ap.add_argument("--scan", action="store_true", help="only list nearby Synap* devices")
    ap.add_argument("--log-dir", type=Path, default=Path(__file__).resolve().parent / "logs",
                    help="where the run log goes (default: tests/logs)")
    args = ap.parse_args()
    if args.scan:
        asyncio.run(scan_only())
        return 0
    args.raw = []  # (host time, serial line) for the log
    t0 = time.monotonic()
    rep = asyncio.run(run(args))
    text = io.StringIO()
    with contextlib.redirect_stdout(text):
        rep.print()
    print(text.getvalue(), end="")
    # Same evidence trail as check_serial.py: serial lines with host times, then the report.
    args.log_dir.mkdir(parents=True, exist_ok=True)
    log = args.log_dir / f"{time.strftime('%Y%m%d-%H%M%S')}_ble{'_live' if args.live else ''}.log"
    with log.open("w") as f:
        for host_t, line in args.raw:
            f.write(f"{host_t - t0:.3f} {line}\n")
        f.write(text.getvalue())
    print(f"log: {log}")
    return 0 if rep.passed else 1


if __name__ == "__main__":
    sys.exit(main())
