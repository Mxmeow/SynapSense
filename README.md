# SynapSense - wrist-worn seizure detection (EE4144 Embedded Challenge, Fall 2026)

Board: Seeed Studio XIAO nRF52840 **Sense** (LSM6DS3TR-C IMU, nRF52840 BLE), PlatformIO, Arduino framework on the Seeed/Adafruit nRF52 core with Bluefruit.

`REQUIREMENTS.md` is the spec: what the finished board must do, the serial/Teleplot and BLE contracts, and how each requirement is checked.

## Layout

| Path | Contents |
| --- | --- |
| `REQUIREMENTS.md` | Requirements, rubric map, scenario table, phone checklist, acceptance run order |
| `firmware/platformio.ini` | Board, framework and environments: `app` (default), `imu_bringup`, `ble_bringup`, `native` (host tests) |
| `firmware/src/app` | **The detection firmware**: IMU -> 10 s window -> GTC detector -> LED + BLE alert + serial/Teleplot |
| `firmware/lib/SynapDetect` | GTC detector, pure C++ (also runs on the Mac): features per 1 s hop, staged state machine, every threshold in `DetectorConfig` |
| `firmware/test/test_detector` | 24 host unit tests of the detector on synthetic motion (`pio test -e native`) |
| `firmware/test/test_recorded`, `firmware/test/fixtures` | Replays motion recorded on the wrist (scenario runs) through the detector and checks each scenario's expected outcome |
| `firmware/lib/SynapBattery` | Raw VBAT reading (shared by `app` and `ble_bringup`) |
| `firmware/lib/SynapGauge` | Battery percent from VBAT, reporting unknown when no cell is connected (pure C++, host-tested) |
| `firmware/test/test_gauge` | 8 host unit tests of the battery gauge, including the measured no-cell VBAT pattern |
| `firmware/lib/SynapIMU` | Interrupt-driven IMU driver: INT1 data-ready, 52 Hz nominal (measured at boot, 54.0 Hz on our board), +/-16 g, +/-2000 dps, gyro bias, drop/clip counters |
| `firmware/lib/SynapRecorder` | 10 s ring buffer, event snapshot, chunked `#DUMP` |
| `firmware/lib/SynapBLE` | The BLE contract: SynapSense service (ALERT/STATUS/CONTROL), Battery and Device Info services |
| `firmware/lib/SynapLED` | Timer-driven RGB LED patterns (boot, heartbeat, pre-alert, alarm, fault) |
| `firmware/lib/SynapProto` | Serial line protocol: Teleplot lines, `#TAG` lines, command input |
| `firmware/src/imu_bringup` | Streams the IMU to Teleplot in the contract format; proves acquisition and the data window |
| `firmware/src/ble_bringup` | Full BLE contract with a TEST alert; proves the phone link |
| `tests/check_serial.py` | Serial contract, dump and detection scenario checks |
| `tests/check_ble.py` | BLE contract checks, with this Mac acting as the phone |
| `tests/sim_device.py`, `tests/selftest.py` | Simulated device on a pty and a self-test proving the serial checker catches each fault |
| `tests/synap_contract.py` | Every limit and format the checkers use (keep in sync with `REQUIREMENTS.md`) |
| `tests/analyze_recordings.py` | Reproduces REQUIREMENTS.md 4.4-4.5: how to combine x, y, z, and the teammate branch's detector replayed on the recordings |
| `tests/make_fixtures.py` | Turns scenario logs into `firmware/test/fixtures` for `test_recorded` |
| `tests/logs/` | One log per checker run; attach to the report |
| `phone/` | **iPhone app** (SwiftUI): auto-connects to the board, lock-screen notifications for every alert with Cancel/Acknowledge buttons, status card, alert history. See "Phone app" below |
| `phone/GlenKit` | The BLE protocol and alert-to-notification logic as a Swift package, tested on the Mac (`swift test`) |
| `docs/report/` | The one-page PDF report (rubric item 2) and its Word source; `build.py` regenerates the .docx (python-docx), then Word exports the PDF |
| `case/` | **3D-printed enclosure** (STEP): watch body with reset and LED holes, bottom cover, reset plunger, USB-C plug. See `case/README.md` |

How detection works is summarised in REQUIREMENTS.md section 4.1; the thresholds are in `firmware/lib/SynapDetect/SynapDetect.h`.

## Installed on this Mac

| Tool | Version | Used for |
| --- | --- | --- |
| PlatformIO Core / VS Code extension | 6.2.0 / 3.3.4 | build and upload |
| Seeed platform `platform-seeedboards` (git) | | board definitions |
| `framework-arduinoadafruitnrf52` (Seeed) | 1.10101.0 | Arduino core and Bluefruit |
| `toolchain-gccarmnoneeabi`, `tool-adafruit-nrfutil` | | compiler, DFU upload over USB |
| Seeed Arduino LSM6DS3 | 2.0.8 | IMU register access |
| arduinoFFT (kosme) | 2.0.4 (`^2.0.0`) | dominant frequency (`lib_deps`, fetched on first build) |
| Teleplot VS Code extension | 2.0.1 | live plots |
| `tests/.venv` with pyserial 3.5, bleak 3.1.0 | Python 3.14 | checkers |

To rebuild the Python environment: `python3 -m venv tests/.venv && tests/.venv/bin/pip install -r tests/requirements.txt`.

On the phone, install **nRF Connect for Mobile** (Nordic Semiconductor, free, iOS or Android).
It is still the reference tool for the phone checklist (REQUIREMENTS.md 6.4); the SynapSense app below is for everyday use.

## Phone app (iPhone)

`phone/` is a SwiftUI app that replaces the manual nRF Connect setup.
It finds the board by its service UUID, connects, subscribes to ALERT and STATUS, reads the stored alert (B7), and reconnects by itself, also in the background (`bluetooth-central` background mode).
Every alert becomes a notification: PRE carries an "I'm OK - cancel" button (sends `CANCEL`) and EVT/CLR an "Acknowledge" button (sends `ACK`, clears delivered notifications).
A link that stays down for 20 s raises a "Lost connection" notification.
The screen shows the board state as a colored card (with a "No heartbeat" warning after 25 s without STATUS), TEST/ACK/CANCEL buttons, and a persistent alert history with a Clear action.

Build and install (needs Xcode and a free Apple ID; a free-account install expires after 7 days, re-run from Xcode to renew):

```sh
brew install xcodegen                     # once
cd phone && xcodegen && open SynapSense.xcodeproj
```

In Xcode: select the SynapSense target, Signing & Capabilities, choose your Team (your Apple ID).
If Xcode says the bundle identifier is taken, change `PRODUCT_BUNDLE_IDENTIFIER` in `phone/project.yml` and run `xcodegen` again.
Plug in the iPhone, pick it as the run destination, press Run.
On the iPhone: Settings, General, VPN & Device Management, trust your developer certificate; enable Developer Mode if asked; allow Bluetooth and notifications on first launch.
The board accepts one connection: disconnect nRF Connect and stop `check_ble.py` first.

`cd phone/GlenKit && swift test` runs the protocol and notification-logic tests on the Mac (11 cases, using payloads seen on the board).

## Commands

From `firmware/` (`pio` is `~/.platformio/penv/bin/pio`):

```sh
pio test -e native                        # detector, battery-gauge and recorded-motion tests on the Mac, no board, ~8 s
pio run -e app -e imu_bringup -e ble_bringup   # build everything
pio run -e app -t upload                  # flash the detection firmware (close Teleplot / monitors first)
pio device monitor                        # plain serial monitor at 115200
```

Upload troubleshooting.
The board shows USB PID `0x8045` when running firmware and `0x0045` in the bootloader (`py check_serial.py ports` prints it).
If an upload fails with `No data received on serial port`, the bootloader is wedged and stops answering, even to the 1200-baud reset.
Unplug and replug the USB cable (or press reset once), then upload again.
A double-tap of reset also works: the board then mounts a `XIAO-SENSE` drive.

From `tests/` (`py` is `.venv/bin/python`):

```sh
py selftest.py                            # ~80 s, no board: proves the serial checker catches faults
py check_serial.py ports                  # find the XIAO
py check_serial.py contract --stage imu   # imu_bringup, board flat and still
py check_serial.py dump                   # snapshot and dump
py check_serial.py fault                  # cuts the IMU supply for ~3 s: stall detection and recovery
py check_serial.py contract               # app firmware (also checks features and state)
py check_serial.py scenario --list        # detection scenarios
py check_serial.py scenario seizure       # prompts you through the motion
py check_ble.py --serial auto             # ble_bringup or final firmware, ~75 s
py check_ble.py --serial auto --live 120  # final firmware: also wait for a real EVT alert
```

The first `check_ble.py` run makes macOS ask whether the terminal app may use Bluetooth; allow it.
The XIAO takes one central at a time, so disconnect the phone before running `check_ble.py`.

## Status (2026-12-05, on hardware)

- Steps 1-4 and 6 of the acceptance run order pass: `selftest.py` 12/12, both envs build with 0 warnings, upload works, `contract --stage imu` 27/27 MUST, `dump` 10/10, `check_ble.py --serial auto` 32/32 (3 runs in a row).
- BLE numbers: alert latency 33-44 ms, STATUS every 10.0 s, re-advertising 0.1-0.2 s after disconnect.
- BLE setup in this room loses about 1 in 30 connections to a supervision timeout (reason 0x08, radio environment; the LF crystal config is correct). `check_ble.py` retries once and reports it as a SHOULD warning.
- Fixed on hardware: gyro bias was averaged before the gyro settled (4.1 dps residual, now 0.1); `fs` now reports the measured IMU rate (54.03 Hz); CONTROL is readable so its `Control` label is visible.
- Detection firmware (`app`) written and building with 0 warnings; `pio test -e native` passes 43/43 (24 detector, 8 battery gauge, 11 recorded-motion replays), and planted bugs in the detector (the confirmation count, the one-event-per-episode rule, the rotation and the rhythm thresholds) are each caught by a test.
- `app` on the board (step 8): `contract` 38/38 with 0 warnings; `dump` 10/10; `check_ble.py --serial auto` 32/32 with alert latency 32-45 ms. Each detector hop takes 3.9 ms (`dsp_us`) against 18.5 ms between samples, no drops, and the 4 KB loop stack keeps 2.3 KB free (`stack_free`).
- Axis signs confirmed (A6): az reads +1.02 g with the board flat chip side up and -0.95 g chip side down.
- The first `app` upload left the bootloader wedged; a USB replug fixed it (see Upload troubleshooting).
- Phone checklist and LED patterns checked by eye on an iPhone (nRF Connect): `TST`, `PRE` -> `EVT` -> `CLR`, `ACK`, user `CANCEL`.
- All 10 motion scenarios run worn on the wrist: every MUST passed with the original thresholds, while `run` and `brush` raised false alarms.
  Retuned (rotation >= 250 dps, rhythm band 2.5-8 Hz) and re-run on the board: `seizure` 1 event 10.9 s after onset, `run` 0 events; very vigorous brushing still raises one, accepted as a documented limitation (REQUIREMENTS.md section 4.3).
- 2026-12-07: `domf` now comes from arduinoFFT on the 3-axis vector spectrum (course FFT guide), `energy`/`p2p` use the Euclidean distance from the mean, `jerk` is reported, and a stalled IMU is detected and recovered at runtime; why and how is in REQUIREMENTS.md sections 4.4 and 4.5.
  Host tests 43/43, `selftest.py` 16/16, all three envs build with 0 warnings.
  On the board (`run_all.sh --upload`): `contract` 39/39, `dump` 10/10, `fault` 7/7 (stall reported 1.1 s after the IMU supply was cut, recovered after 3.2 s, samples back at 54.0 Hz), BLE 32/32 with alert latency 36-45 ms.
  A detector hop now takes about 6 ms (`dsp_us` 5.9-6.8 ms, in ~1 ms ticks; 3.9 ms before the FFT), 11.7 ms on the very first hop while arduinoFFT builds its window table, against 18.5 ms between samples: no drops.
- 2026-12-07 evening: firmware comments (machine code unchanged), the scenario runner waits for MONITOR, and `run_all.sh` on the board passes with 0 warnings (host tests 44/44, selftest 17/17).
  Worn: `seizure` confirmed 9.2 s after onset; `tonic_clonic` confirmed 4.9 s after the clonic onset with fast jerking, and missed twice with slow (about 2 Hz) arm swings, the documented limitation (REQUIREMENTS.md 4.3).
- Every automated acceptance step passes on the current firmware (REQUIREMENTS.md section 9, with log names), including the live BLE alert (EVT 12.6 s after the shake prompt). Scenario steps and the BLE live prompt now beep and show a banner; `check_ble.py` saves its run to `tests/logs/` too.
- Enclosure printed (yellow, `case/` files): the board and LiPo fit, the status LED shows through the new LED window, and the reset hole lines up. The one-page report (`docs/report/`) uses this photo. All 14 acceptance steps are done.
- Battery gauge checked with the LiPo attached: `batt=-1` for the first 30 s by design, then a steady 36 % at VBAT 3.62-3.64 V. The percentage is a linear 3.3-4.2 V estimate.
