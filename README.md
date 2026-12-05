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
| `firmware/test/test_detector` | 20 host unit tests of the detector on synthetic motion (`pio test -e native`) |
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
| `tests/logs/` | One log per checker run; attach to the report |

How detection works is summarised in REQUIREMENTS.md section 4.1; the thresholds are in `firmware/lib/SynapDetect/SynapDetect.h`.

## Installed on this Mac

| Tool | Version | Used for |
| --- | --- | --- |
| PlatformIO Core / VS Code extension | 6.2.0 / 3.3.4 | build and upload |
| Seeed platform `platform-seeedboards` (git) | | board definitions |
| `framework-arduinoadafruitnrf52` (Seeed) | 1.10101.0 | Arduino core and Bluefruit |
| `toolchain-gccarmnoneeabi`, `tool-adafruit-nrfutil` | | compiler, DFU upload over USB |
| Seeed Arduino LSM6DS3 | 2.0.8 | IMU register access |
| Teleplot VS Code extension | 2.0.1 | live plots |
| `tests/.venv` with pyserial 3.5, bleak 3.1.0 | Python 3.14 | checkers |

To rebuild the Python environment: `python3 -m venv tests/.venv && tests/.venv/bin/pip install -r tests/requirements.txt`.

On the phone, install **nRF Connect for Mobile** (Nordic Semiconductor, free, iOS or Android).

## Commands

From `firmware/` (`pio` is `~/.platformio/penv/bin/pio`):

```sh
pio test -e native                        # detector and battery-gauge unit tests on the Mac, no board, ~8 s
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
- Detection firmware (`app`) written and building with 0 warnings; `pio test -e native` passes 28/28 (20 detector, 8 battery gauge), and planted bugs in the detector (the confirmation count, the one-event-per-episode rule and the rhythm gate) are each caught by a test.
- `app` on the board (step 8): `contract` 38/38 with 0 warnings; `dump` 10/10; `check_ble.py --serial auto` 32/32 with alert latency 32-45 ms. Each detector hop takes 3.9 ms (`dsp_us`) against 18.5 ms between samples, no drops, and the 4 KB loop stack keeps 2.3 KB free (`stack_free`).
- Axis signs confirmed (A6): az reads +1.02 g with the board flat chip side up and -0.95 g chip side down.
- The first `app` upload left the bootloader wedged; a USB replug fixed it (see Upload troubleshooting).
- Still open: steps 5, 7 and 9-12 (Teleplot and LEDs by eye, phone checklist, motion scenarios, live BLE alert), all needing someone to handle or wear the board.
