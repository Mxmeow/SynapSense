# SynapSense - requirements and acceptance tests

What the finished wrist wearable must do, and exactly how each requirement is checked.
Source documents: `SynapSense_Seizure_Detection_Project_Description.pdf` (rubric, section 8) and `XIAO_nRF52840_BLE_PlatformIO_Guide.pdf`.
Numeric limits live in `tests/synap_contract.py`; if one changes, change it there and here together.

**MUST** requirements gate acceptance (a failing MUST makes the checker exit non-zero).
**SHOULD** requirements are reported as warnings; meet them where possible and explain any misses in the one-page PDF.

The **Verify** column says how each requirement is checked:

| Verify tag | Meaning |
| --- | --- |
| `contract` | `tests/check_serial.py contract` with the board still and flat on the table |
| `dump` | `tests/check_serial.py dump` |
| `scn:<name>` | `tests/check_serial.py scenario <name>` (operator performs the motion) |
| `ble` | `tests/check_ble.py` (this Mac acts as the phone) |
| `phone` | Manual check with nRF Connect on a phone (checklist in section 6.4) |
| `teleplot` | Visual check in the Teleplot panel in VS Code |
| `review` | Code review against the stated rule |
| `look` | Visual check of the board |

## Rubric map

| Rubric item (points) | Requirements |
| --- | --- |
| 1 Enclosure and 22 mm strap (10) | M1-M4 |
| 2 One-page PDF (15) | M5-M6 |
| 3 PlatformIO project (5) | P1-P4 |
| 4 IMU acquisition and on-device data window (20) | A1-A9, S1-S8 |
| 5 Classifier / signal processing (20) | D1-D9 and the scenario table |
| 6 BLE link to phone with notifications (20) | B1-B12 |
| 7 Efficient use of LEDs, timers, GPIO, interrupts (10) | E1-E6, L1-L6 |

## 1. Platform and build (P)

| ID | Level | Requirement | Verify |
| --- | --- | --- | --- |
| P1 | MUST | `firmware/` is a PlatformIO project using the Arduino framework on the Seeed/Adafruit nRF52 core with Bluefruit, as in the BLE guide. | review |
| P2 | MUST | Board is `seeed-xiao-afruitnrf52-nrf52840-sense`. | review |
| P3 | MUST | Every environment builds (`pio run -e <env>` for each `[env:...]`) with 0 errors and 0 compiler warnings in project code (`src/`, `lib/Synap*`). | `pio run` |
| P4 | MUST | `pio run -e <env> -t upload` flashes the board over USB. If the port disappears, a double-tap of reset enters the bootloader and upload works again. | upload |

Notes on P2 and the build, found while setting up:

- The guide's board ID, `seeed-xiao-afruitnrf52-nrf52840`, is the **non-Sense** variant.
  The IMU library only switches to the internal I2C bus (`Wire1`) when `TARGET_SEEED_XIAO_NRF52840_SENSE` is defined, which only the Sense variant does.
  With the guide's ID the IMU is powered but read on the wrong bus, so `WHO_AM_I` fails.
  The Sense ID also matches the board's USB PID (`0x8045`) for upload port detection.
- `lib_ldf_mode = deep+` keeps the build independent of include order.
  With the default `chain` mode, whether `Wire` finds `Adafruit_TinyUSB.h` depends on which headers the sources include: our `ble_bringup` env failed with `Adafruit_TinyUSB.h: No such file`, while a single `main.cpp` that includes `Wire.h` itself builds fine.

## 2. USB serial and Teleplot contract (S)

The board prints ASCII lines ending in `\n` over USB CDC.
There are three kinds of line:

```
>ax:12345:0.012            Teleplot telemetry: >name:<device millis>:<value>
#EVT t=12345 id=3 conf=87 dur=14.2   machine-readable tag: #NAME t=<device millis> key=value ...
anything else              free-text log (Teleplot shows it in its log pane)
```

Only one task (the Arduino loop) may print, so lines never interleave mid-line.

| ID | Level | Requirement | Verify |
| --- | --- | --- | --- |
| S1 | MUST | USB CDC at 115200 baud (the PlatformIO `monitor_speed`). Every `>` line matches `>name:<int ms>:<number>`. | contract |
| S2 | MUST | `#INFO fw= fs= win= hop= arange= grange=` is printed at boot and within 1 s of receiving `i`. `fs` is the sample rate in Hz (25-104); `win` and `hop` are in samples. | contract, dump |
| S3 | MUST | Raw telemetry for **every** sample: `ax ay az` (g, 3 decimals), `gx gy gz` (dps, 1 decimal, bias removed), `amag` = \|a\| (g), `gmag` = \|w\| (dps). Timestamps are device `millis()`. | contract, teleplot |
| S4 | MUST | Feature telemetry once per hop: `energy p2p domf rhythm score state` (see D1). The app also sends `arms` and `grms` (the per-hop intensity and rotation the detector gates on) and `jerk`. | contract `--stage full` |
| S5 | MUST | `#STAT up= state= ble= sub= drop= clip= batt= led=` every 5000 +/- 300 ms. `batt` is percent, or `-1` when no cell is detected (on USB power without a LiPo the charger makes VBAT swing between about 3.7 and 4.1 V, which `SynapGauge` recognizes). `led` counts LED pattern steps since boot (L6). | contract |
| S6 | MUST | Event tags, each with `t=`: `#PRE` (pre-alert started), `#EVT id= conf= dur=` (confirmed event, conf 0-100, dur in s), `#CLR id=` (event over), `#CAN` (pre-alert cancelled), `#TEST id=`, `#ACK`, `#FAULT code=` (`IMU` at boot, `IMU_STALL` at runtime), `#IMU recovered retries=`. Also `#RES id=` (jerking resumed during cooldown: same event, no new `#EVT`) and `#ARM` (cooldown over). | scn:\*, dump |
| S7 | MUST | Serial commands (one character, newline optional): `i` info, `t` test alert (full alert path incl. BLE and snapshot), `d` dump snapshot, `a` acknowledge, `c` cancel pre-alert, `r` toggle raw telemetry, `f` cut the IMU supply to test the fault path (USB only, never over BLE). Unknown characters print `#CMD unknown=<c>`. | dump, fault |
| S8 | MUST | Dump format: `#DUMP id= n= fs=`, then `n` rows `ax,ay,az,gx,gy,gz` in g and dps, then `#END id=`. | dump |

`state` codes: 0 MONITOR, 1 CANDIDATE (pre-alert), 2 ALARM, 3 COOLDOWN, 4 FAULT.

Teleplot use: open the Teleplot panel in VS Code, choose the `/dev/cu.usbmodem...` port at 115200 and press Open.
Each channel gets its own plot; drag `ay` and `az` onto the `ax` plot to overlay the axes.
Close Teleplot before running `check_serial.py`, because only one program can read the port.

## 3. IMU acquisition and on-device data window (A)

| ID | Level | Requirement | Verify |
| --- | --- | --- | --- |
| A1 | MUST | At boot, `WHO_AM_I` reads `0x6A`. On failure: `#FAULT code=IMU`, fault LED (L5), no crash, no detection. At runtime, 1 s without a sample raises `#FAULT code=IMU_STALL`, an `FLT` alert and STATUS state 4; the firmware then power-cycles the IMU every 2 s until it answers (`#IMU recovered`), keeping the boot calibration. | contract, review, fault |
| A2 | MUST | Sampling is driven by the IMU data-ready interrupt (INT1, P0.11) or a hardware timer, not by a `delay()`-paced loop. | review |
| A3 | MUST | `fs` in `#INFO` is the rate measured at boot, not the nominal ODR, and the signal processing uses it. The rate measured from device timestamps over 15 s is within 3 % of it. (On our board the LSM6DS3TR-C runs 3.9 % fast: 54.03 Hz at nominal 52 Hz, which would skew `domf` if 52 were assumed.) | contract |
| A4 | MUST | No gap between consecutive samples longer than 2 sample periods, and the `drop` counter does not increase during a 15 s run. | contract |
| A5 | MUST | Flat and still on the table: mean \|a\| is 0.94-1.06 g, std of \|a\| < 0.02 g, mean \|w\| < 2 dps after gyro bias removal, and `amag` equals sqrt(ax²+ay²+az²). Gyro bias is averaged only after the gyro has settled (the first 0.5 s after power-up is discarded); averaging from power-up left a 4 dps residual on our board. | contract |
| A6 | SHOULD | Axis signs: flat face-up gives az about +1 g; resting on each edge gives about +/-1 g on that axis. | contract (az), teleplot (other axes) |
| A7 | MUST | Ranges of at least +/-8 g and +/-1000 dps so convulsive motion does not clip; the `clip` counter does not increase at rest. | contract |
| A8 | MUST | A ring buffer on the controller always holds the most recent 10 s of raw 6-axis samples (the "data window" of rubric item 4). | dump |
| A9 | MUST | On `#EVT` (and on `t`), the last 10 s are frozen into a snapshot with that event's id, so `d` returns the data leading up to the event. The dump runs in chunks, so sampling continues during it. | dump |

## 4. Signal processing and detection (D)

Target: generalized and focal-to-bilateral tonic-clonic seizures, meaning sustained, rhythmic, high-amplitude wrist motion.
The detector is staged: features per window, then a candidate stage (pre-alert), then a persistence check before an event is confirmed.

| ID | Level | Requirement | Verify |
| --- | --- | --- | --- |
| D1 | MUST | Overlapping windows of 2-5 s with a hop of 1 s or less. Every hop the firmware computes and publishes: `energy` (mean squared Euclidean distance \|a - mean(a)\|², g²), `p2p` (twice the largest \|a - mean(a)\|, g), `domf` (dominant frequency of the 3-axis spectrum in 1-12 Hz, Hz), `rhythm` (0-1, autocorrelation peak in the clonic band), `score` (0-100), `state`. The three axes are combined as a vector, never as \|a\| for frequency or rhythm (section 4.4). | contract `--stage full` |
| D2 | MUST | At rest: `state` stays 0 and no `#PRE` or `#EVT` is raised. | contract `--stage full`, scn:rest |
| D3 | MUST | Multi-feature confirmation: a confirmed event needs high energy **and** rhythmic motion in a convulsive frequency band **and** persistence. A single feature crossing a threshold never raises `#EVT` on its own. | review, scn:impacts, scn:short_shake |
| D4 | MUST | Hysteresis: separate trigger and reset thresholds, written as named constants in one place. | review |
| D5 | MUST | One episode raises exactly one `#EVT` (cooldown); `#CLR` follows within 30 s after motion stops. | scn:seizure |
| D6 | MUST | Latency: `#EVT` within 20 s of convulsion onset. Onset is measured from the data as the first sample with \|amag - 1 g\| > 0.5 g. | scn:seizure |
| D7 | SHOULD | Two-stage alert: `#PRE` and the pre-alert LED come before `#EVT`, and `c` (serial) or `CANCEL` (BLE) during the pre-alert cancels it with `#CAN`. If nobody cancels, the event is confirmed automatically, so the wearer never has to respond. | scn:cancel, scn:seizure |
| D8 | MUST | The algorithm uses only integer or float math that runs in real time at `fs` (no sample drops while computing; see A4 during scn:seizure). | scn:seizure log, review |
| D9 | SHOULD | Detection constants and the reasoning behind them are documented, and the one-page PDF reports the scenario results below. | review |

### 4.1 Implementation (`firmware/lib/SynapDetect`)

One decision per hop of 1 s, over a 256-sample window (4.7 s at 54 Hz).
A hop is **hot** only if all three gated features hold (D3); the numbers are the `DetectorConfig` defaults (D4), tuned on the worn scenario runs (section 4.3):

| Feature | Computed over | Hot if |
| --- | --- | --- |
| `arms`: RMS of the Euclidean distance \|a - mean(a)\| (gravity removed) | last hop | >= 0.6 g |
| `grms`: RMS of \|w\|, the angular-rate magnitude | last hop | >= 250 dps |
| `rhythm`: peak of the normalised 3-axis autocorrelation a(t)·a(t+L), at a lag whose frequency lies in the band | window | >= 0.4, at 2.5-8 Hz |
| `domf`: dominant frequency of the 3-axis spectrum (arduinoFFT, Hann window, axis power spectra summed, 1-12 Hz search, parabolic interpolation) | window | reported, not gated |
| `energy`, `p2p`, `jerk` (RMS of \|da/dt\| over the last hop, g/s) | window / last hop | reported, not gated |

`domf` and `rhythm` are deliberately separate measurements, matching the project description's "dominant frequency" and "periodicity".
`domf` reports the true strongest frequency even outside the band (jogging reads about 2.3 Hz), but it does not gate: a seizure with large, slow limb movement can put the strongest spectral peak below the band while its jerks still form a clear rhythm inside it.
The FFT window is the same 256 samples (a power of 2, as arduinoFFT requires), so the resolution is fs/N = 0.21 Hz and the Nyquist limit 27 Hz.
A hop is **cold** when `arms` < 0.25 g (hysteresis against the 0.6 g trigger).
3 consecutive hot hops raise the pre-alert, 10 hot hops in total confirm the event (about 10 s of jerking, so roughly 10-12 s after onset), 2 cold hops cancel a pre-alert, 5 cold hops clear an alarm, and 30 cold hops end the cooldown.
`score` is 50 when every gated feature sits exactly at its threshold and 100 at twice the threshold; `conf` in `#EVT` is the mean score of the hot hops.

`pio test -e native` runs the same code on the Mac in two suites.
`test/test_detector` (24 tests) uses synthetic motion: feature accuracy, a 2 Hz rhythm staying out of band (and reported at 2 Hz), orientation invariance (the same swing along x, y, z and diagonally gives the same features), Euclidean units for `energy`, `p2p` and `jerk`, every MUST scenario, a 120 s seizure, a 3 s pause and an 8 s lull (both stay one event), two episodes (two events), user cancel, gentle rhythmic motion, and vigorous arrhythmic and quasi-rhythmic motion (no event).
Its seizure-like signals are scaled to the rotation measured on the wrist (600 dps peak).
`test/test_recorded` (12 tests) replays the raw IMU streams recorded on the wrist during the scenario runs (`test/fixtures/`, made by `tests/make_fixtures.py`) and asserts the scenario table's expected outcome for each, except vigorous brushing and slow (about 2 Hz) clonic jerking, which are printed as the known limitations below.
Planted bugs in the confirmation count, the one-event-per-episode rule, the rotation threshold, the rhythm threshold, a single-axis FFT and an FFT of \|a - mean(a)\| are each caught by a test (the last one by eight, including both recorded seizures).

### 4.2 Scenario table

Run each with `tests/check_serial.py scenario <name>` while wearing the board (except `rest`).
Each run is logged to `tests/logs/<time>_<name>.log`, which is evidence for the report.

| Scenario | Level | Motion script | Expected |
| --- | --- | --- | --- |
| `rest` | MUST | Flat on the table, 60 s | 0 events |
| `desk` | MUST | Typing, writing, phone use, 60 s | 0 events |
| `walk` | MUST | Normal walking with arm swing, 60 s | 0 events |
| `impacts` | MUST | About 6 hard table slaps, 30 s | 0 events |
| `short_shake` | MUST | Still 10 s, vigorous shake 5 s, still 25 s | 0 events |
| `seizure` | MUST | Still 10 s, rhythmic vigorous whole-arm jerking about 3-5 per second for 30 s, still 30 s | exactly 1 `#EVT` within 20 s of onset |
| `tonic_clonic` | SHOULD | Still 10 s, rigid arm with fine tremor 8 s, clonic jerking 30 s, still 30 s | exactly 1 `#EVT` |
| `run` | SHOULD | Jogging in place, 60 s | 0 events |
| `brush` | SHOULD | Brushing teeth with the instrumented hand, 60 s | 0 events |
| `cancel` | SHOULD | As `seizure`; the script sends `c` as soon as `#PRE` appears | `#PRE`, `#CAN`, 0 `#EVT` |

Expect `brush` and `run` to be the hardest false-alarm cases, since their motion is rhythmic in the same band.
If they fail, keep the MUST scenarios passing and list them as known limitations in the PDF; that is the honest outcome the project description anticipates.

### 4.3 Scenario results and tuning (2026-12-05, board worn on the wrist)

The first round ran with the original defaults (rotation >= 150 dps, rhythm band 1.5-8 Hz).
All MUST scenarios passed, but `run` and `brush` each raised a confirmed event.

| Scenario | Round 1, original defaults (on the board) | Same recordings, tuned defaults (replay) | Round 2, tuned defaults (on the board) |
| --- | --- | --- | --- |
| `rest`, `desk`, `walk`, `impacts` | 0 events, 0 pre-alerts | 0 events, 0 pre-alerts | - |
| `short_shake` | 1 pre-alert, cancelled 4 s after the shake (5 s hot) | same | - |
| `seizure` | 1 `#EVT` 11.5 s after jerking began, conf 93 | 1 `#EVT` 12 s after jerking began | 1 `#EVT` 10.9 s after jerking began, conf 97 |
| `tonic_clonic` | 1 `#EVT` 12 s after clonic onset (20 s after tonic onset), conf 88 | 1 `#EVT` 12 s after clonic onset | - |
| `run` | **1 `#EVT`** at 13 s (false alarm) | 0 events, 0 pre-alerts | 0 events, 0 pre-alerts |
| `brush` | **1 `#EVT`** at 15 s (false alarm) | 1 pre-alert only (7 s hot), no event | **1 `#EVT`** (brushed harder: see below) |
| `cancel` | `#PRE`, user `#CAN` 0.2 s later, 0 `#EVT` | not replayed (needs the live cancel) | - |

What separated them, per hop while the motion was strong and rhythmic:

| Motion | Rhythm frequency (median) | Rotation RMS (10th percentile / median) |
| --- | --- | --- |
| `seizure` | 6.6 Hz | 392 / 481 dps |
| `tonic_clonic` (clonic part) | 6.0 Hz | 326 / 436 dps |
| `run` | 2.3 Hz | 147 / 210 dps |
| `brush` | 3.5 Hz | 135 / 180 dps |

Raising the band floor to 2.5 Hz removes jogging cadence, and raising the rotation threshold to 250 dps removes ordinary brushing.
Both leave margin on the seizure side: the weakest seizure hops still rotated at about 330 dps.

In round 2 the second brushing run was much more vigorous for its first 14 s (about 4 Hz, 290-580 dps, rhythm 0.41-0.52, 1.0-1.6 g) and confirmed an event.
That motion sits inside the seizure feature region.
Excluding it would need rotation >= 300 dps and rhythm >= 0.5, which passes all recordings but leaves the `tonic_clonic` run (typical rhythm 0.55) with almost no margin.
We kept 250 dps and 0.4 and accept vigorous brushing as a known false alarm: the 3 s pre-alert gives the wearer about 7 s to send `CANCEL` before the event is confirmed.

Round 3 (2026-12-07, firmware with the FFT feature and IMU recovery, same thresholds):

| Scenario | Result on the wrist |
| --- | --- |
| `seizure` | 1 `#EVT` 9.2 s after jerking began, conf 95; cleared 6 s after stopping |
| `tonic_clonic`, two runs with slow, large arm swings | **Missed**: the jerking was 1.9-2.5 Hz at 120-300 dps (typically about 2.2 Hz, 190 dps), below the 2.5 Hz / 250 dps thresholds and the same as jogging (2.3 Hz, 210 dps). Saved as the `tonic_clonic_slow` replay (printed, not asserted). |
| `tonic_clonic`, fast jerking as the script asks (6.1 Hz, about 1300 dps) | 1 `#EVT` 4.9 s after the clonic onset, conf 90. The tonic phase was performed with shaking (4.8 Hz), so this run does not show tonic insensitivity; round 1 does. |

Round 4 (2026-12-07, same firmware, every jerking test redone with the wearer watching the screen): `seizure` EVT 10.0 s after onset, conf 99; `tonic_clonic` EVT 3.3 s after the clonic onset (the tonic phase was again performed with shaking); `short_shake` 0 EVT, one PRE that cancelled itself 5 s after the shake; `cancel` user CAN 0.3 s after the PRE and no EVT through 30 s of continued jerking; BLE live EVT 12.6 s after the prompt.

The two missed runs are the slow-convulsion limitation in practice: on the wrist, jerking at about 2 per second is indistinguishable from jogging by these features, so catching it would bring back the jogging and brushing false alarms.
Limitations to state in the PDF: very vigorous tooth-brushing can raise a false alarm (mitigated by cancelling the pre-alert); the thresholds come from one person simulating seizures, so a gentler real convulsion could fall below 250 dps; the tonic phase is not detected, only the clonic jerking; and clonic jerking slower than 2.5 Hz from the outset would not be counted (once an event is confirmed, slowing jerks do not clear it, because clearing needs the arm to go still).

### 4.4 Combining x, y and z: Euclidean geometry, applied in the right place (2026-12-07)

Question from the team: use the Euclidean distance of x, y, z rather than each axis separately.
The direction is right: the wrist turns, so any single axis can miss the motion, while Euclidean quantities do not depend on orientation.
Where the Euclidean step is applied matters, though.
A 4 Hz, 1 g swing on top of gravity, analysed four ways (dominant frequency of a Hann-windowed 256-point FFT; `tests/analyze_recordings.py` reproduces every table in this section and the next):

| Swing direction | One axis (x) | \|a\| raw magnitude | \|a - mean(a)\| distance | Vector: axis spectra summed |
| --- | --- | --- | --- | --- |
| along gravity | noise (8.63 Hz) | 4.01 Hz | **8.01 Hz** | 4.01 Hz |
| perpendicular to gravity | 4.01 Hz | **8.01 Hz** | **8.01 Hz** | 4.01 Hz |
| 45 degrees | 4.00 Hz | 4.00 Hz | **8.01 Hz** | 4.00 Hz |
| along y | noise (2.35 Hz) | **8.01 Hz** | **8.01 Hz** | 4.00 Hz |

Taking a length first rectifies the motion: a back-and-forth swing becomes two pulses per cycle, so the frequency doubles.
\|a\| also mostly sees only the part of the motion along gravity.
On the wrist recordings (median over the seconds that pass the intensity gates):

| Recording | Vector spectrum | One axis (x) | \|a\| | \|a - mean(a)\| |
| --- | --- | --- | --- | --- |
| `seizure` | 6.72 Hz | 6.51 Hz | 6.07 Hz | **1.28 Hz** |
| `seizure_2` | 5.07 Hz | 5.00 Hz | 4.43 Hz | **8.47 Hz** |
| `tonic_clonic` | 5.76 Hz | 5.86 Hz | 5.68 Hz | **1.68 Hz** |
| `run`, `run_2` | 2.31, 2.16 Hz | 2.33, 2.27 Hz | 2.32, 2.27 Hz | 3.38, 3.31 Hz |
| `brush`, `brush_vigorous` | 3.59, 3.94 Hz | 3.60, 3.96 Hz | 3.39, 4.11 Hz | 7.36, 7.48 Hz |

The wrist happened to keep enough motion on x in these runs for one axis to work; the synthetic table shows why that cannot be relied on.
\|a\| is biased low on the seizures, and \|a - mean(a)\| is meaningless for every recording.

So the firmware uses Euclidean lengths for intensity (`arms`, `grms`, `energy`, `p2p`, `jerk`) and the Euclidean norm in the frequency domain for frequency (the summed axis power spectra are the squared norm of the 3-D spectrum), with the autocorrelation as its time-domain twin for rhythm.
Replacing the vector spectrum with an FFT of \|a - mean(a)\| breaks detection of both recorded seizures (planted-bug test above).

Features that might separate vigorous brushing from seizures were checked on the same data.
Jerk and the share of power above 8 Hz were higher for the simulated seizures, but mostly because they were faster (5-7 Hz against brushing's 3.5-4 Hz): a speed-independent sharpness (jerk divided by what a smooth swing at the same frequency gives) overlapped (seizures 1.04-1.49, brushing 0.97-1.27).
A seizure at 3-4 Hz would look like brushing on both, so neither is used as a gate; `jerk` is reported for the plots.

### 4.5 The `periodicity-detection` branch, compared on the same recordings

The teammate branch (Lucas's prototype extended on 2026-12-05) also uses Euclidean RMS and a 3-axis autocorrelation, with a 5-sample moving average, a 5 s history, thresholds of 0.5 g and 60 dps, and an event after 2 s when the accelerometer, the gyroscope or their combined score is intense and rhythmic.
Replaying a faithful Python port of it on the eleven wrist recordings:

| Recording | Expected | `periodicity-detection` | `detection-firmware` |
| --- | --- | --- | --- |
| `seizure`, `seizure_2`, `tonic_clonic` | 1 event each | 1 each, 13.6-16.3 s after the scenario starts | 1 each, 22.0-29.9 s after the scenario starts (about 12 s after jerking began) |
| `short_shake` | 0 | 1 | 0 |
| `desk` | 0 | 2 | 0 |
| `walk`, `run`, `run_2`, `brush` | 0 | 1 each | 0 |
| `brush_vigorous` | 0 | 1 | 1 (known limitation) |
| `impacts` | 0 | 0 | 0 |

It confirms faster, but the 60 dps rotation threshold and the either-sensor trigger raise 9 false alarms in 7 of the 8 non-seizure recordings, including desk work.
Its IMU fault handling (retry, fault LED, fault message to the phone) was the part worth taking: the firmware now detects a stalled IMU at runtime and recovers it (A1).

## 5. Local alert LED (L)

The XIAO RGB LED is active-low (drive the pin LOW to light it).
All patterns run from a timer, never from blocking delays in the main loop.

| ID | Level | Requirement | Verify |
| --- | --- | --- | --- |
| L1 | MUST | Boot self-test: red, green, blue, 150 ms each. | look |
| L2 | MUST | Monitoring heartbeat: a 30 ms flash every 5 s, green when a phone is connected and blue while advertising. | look |
| L3 | MUST | Pre-alert (state 1): red blinking at 2 Hz. | look, scn:seizure |
| L4 | MUST | Alarm (state 2): solid red until `ACK` (BLE) or `a` (serial), or until 60 s after `#CLR`. | look, ble |
| L5 | MUST | Fault: red and blue alternating at 1 Hz. | look |
| L6 | MUST | LED timing comes from a software or hardware timer (for example `SoftwareTimer`), not from `delay()` in the loop. The timer keeps running: `#STAT led=` rises between heartbeats. | review, contract |

## 6. BLE link to the phone (B)

The XIAO is the BLE peripheral and GATT server; the phone (nRF Connect) or this Mac (`check_ble.py`) is the central.

### 6.1 GATT layout

| Item | UUID | Properties | Payload (UTF-8 text, 20 bytes or less) |
| --- | --- | --- | --- |
| SynapSense service | `D96E0001-3B84-4843-8030-0CFB9656EB19` | | |
| ALERT | `D96E0002-3B84-4843-8030-0CFB9656EB19` | Read, Notify | `TYPE,id,conf,t_s` e.g. `EVT,3,87,1234` |
| STATUS | `D96E0003-3B84-4843-8030-0CFB9656EB19` | Read, Notify | `ST,state,batt,up_s` e.g. `ST,0,87,1234` (`batt` may be `-`) |
| CONTROL | `D96E0004-3B84-4843-8030-0CFB9656EB19` | Read, Write, Write without response | `TEST`, `ACK`, `CANCEL` (case-insensitive, CR/LF ignored); a read returns the last value written |
| Battery Service | `0x180F` | Read, Notify | standard battery level, % |
| Device Information | `0x180A` | Read | manufacturer `NYU EE4144`, model `SynapSense` |

Every characteristic is readable, because Bluefruit gives each user description (`0x2901`) the same read permission as its characteristic: a write-only CONTROL would hide its `Control` label.
ALERT `TYPE` is one of `NONE` (nothing yet), `PRE`, `EVT`, `CLR`, `CAN`, `TST`, `FLT`.
Text payloads are used so nRF Connect can show alerts directly once its value format is set to UTF-8.
Twenty bytes fit the default ATT MTU on every phone, so no MTU negotiation is needed.

### 6.2 Requirements

| ID | Level | Requirement | Verify |
| --- | --- | --- | --- |
| B1 | MUST | Advertises as `Glen` with the service UUID in the advertising packet, visible within 15 s of power-up. Fast advertising for 30 s, then slow. | ble, phone |
| B2 | MUST | Connects without pairing (open security; acceptable for an educational prototype, and noted in the PDF). | ble, phone |
| B3 | MUST | The GATT layout in 6.1, with the properties shown. SHOULD: Battery and Device Information services, and a user description (`0x2901`) on each custom characteristic: `Alert`, `Status`, `Control`. | ble |
| B4 | MUST | ALERT and STATUS payloads match the formats in 6.1, are 20 bytes or less, and alert ids increase. | ble |
| B5 | MUST | Every alert is notified to a subscribed central within 2 s: 5 of 5 `TEST` writes produce a `TST` notification within 2 s. In the final firmware every `#PRE`, `#EVT`, `#CLR`, `#CAN` on serial has a matching ALERT notification. | ble, scn:seizure + phone |
| B6 | MUST | STATUS is notified every 10 +/- 1.5 s while subscribed. | ble |
| B7 | MUST | The ALERT value is always stored, so a phone that was disconnected during an event reads the latest alert after reconnecting. | ble |
| B8 | MUST | After a disconnect the board advertises again at once (seen by the host within 5 s), and 3 disconnect/reconnect cycles all work. | ble |
| B9 | MUST | CONTROL: `TEST` runs the full test-alert path, `ACK` silences the alarm LED and prints `#ACK`, `CANCEL` cancels a pre-alert. Unknown text is ignored with `#CMD unknown=`, without disconnecting. BLE writes are logged on serial as `#CMD cmd=<CMD> src=ble`. | ble `--serial auto` |
| B10 | SHOULD | No alerts are sent while the board is idle (only `TST` during the test). | ble |
| B11 | SHOULD | Alerts arrive on the phone at 5 m line-of-sight, and through the enclosure while worn. | phone |
| B12 | MUST | End to end on a real phone: nRF Connect shows a `TST` alert after a `TEST` write, and an `EVT` alert during a simulated convulsion (checklist 6.4). | phone, ble `--live` |

### 6.3 Bring-up status

`firmware/src/ble_bringup` implements all of 6.1 and B1-B10 with `TEST` as the only alert source.
Flash it first to prove the link (`check_ble.py --serial auto` should pass) before merging BLE into the detection firmware.

### 6.4 Phone checklist (B12), nRF Connect for Mobile

Install it first: iOS App Store or Google Play, "nRF Connect for Mobile" by Nordic Semiconductor (free).
The board accepts one central at a time, so disconnect the Mac checker first.

1. Power the board. Open nRF Connect, go to Scanner, and find `Glen`. Note the RSSI.
2. Tap **Connect**. The SynapSense service shows as an unknown service with UUID `D96E0001-...`.
3. Battery Service shows a level; Device Information shows `NYU EE4144` / `SynapSense`.
4. On ALERT (`D96E0002`), tap the **subscribe / notify** icon (triple down-arrow or bell). Switch its value format to **UTF-8 / Text**.
5. On STATUS (`D96E0003`), subscribe too: an `ST,...` value appears about every 10 s.
6. On CONTROL (`D96E0004`), tap **write** (up-arrow), choose **Text / UTF-8**, enter `TEST`, and send.
   ALERT updates to `TST,<id>,0,<uptime>` within 2 s, and the LED flashes red.
7. Write `ACK`: the serial monitor shows `#ACK`.
8. Disconnect, wait 3 s, reconnect, and read ALERT: it still shows the last alert (B7).
9. With the final firmware: subscribe to ALERT, put the board on the wrist, and simulate a convulsion.
   Expect `PRE,...` then `EVT,<id>,<conf>,<t>` within 20 s of onset, and `CLR,...` after stopping.
   Take a screenshot for the report.
10. Repeat step 6 from 5 m away with the board in its enclosure (B11).

If the phone still shows old characteristics after a reflash, turn phone Bluetooth off and on to clear its GATT cache.

## 7. Efficiency (E)

| ID | Level | Requirement | Verify |
| --- | --- | --- | --- |
| E1 | MUST | The acquisition path sleeps between samples: the data-ready ISR only gives a semaphore and the task blocks on it, with no busy-wait polling. | review |
| E2 | MUST | LEDs are timer driven (L6), and the timer wakes the CPU only on LED edges. | review |
| E3 | MUST | Unused hardware stays off: the PDM microphone power pin (`PIN_PDM_PWR`) is held LOW. | review |
| E4 | MUST | BLE sends events and a 10 s status, never the raw stream; advertising drops to the slow interval after 30 s. | review, ble |
| E5 | SHOULD | Raw serial telemetry can be turned off (`r`) when no host is reading, and nothing blocks if USB is not connected. | review |
| E6 | SHOULD | Average current measured (USB power meter or bench supply) in monitoring mode and reported in the PDF with an estimated battery life. | measurement |

## 8. Physical build and documentation (M)

| ID | Level | Requirement | Verify |
| --- | --- | --- | --- |
| M1 | MUST | A 3D-printed enclosure holds the XIAO and the LiPo battery securely, with no loose movement of the board (loose fit corrupts IMU data). | look |
| M2 | MUST | Standard 22 mm watch strap lugs, with a strap fitted. | look |
| M3 | MUST | The RGB LED is visible and the USB-C port is reachable without opening the case. | look |
| M4 | SHOULD | `contract` still passes with the board inside the enclosure, worn on the wrist and held still. | contract |
| M5 | MUST | One-page PDF: what is detected (tonic-clonic), how (features, stages, thresholds), what the LED patterns mean, how to connect a phone, and the limitations (not a medical device; misses non-convulsive seizures; known false-alarm activities). | review |
| M6 | SHOULD | The PDF includes the scenario results table and a phone screenshot of an `EVT` alert. | review |

## 9. Acceptance run order

Fill in during the final check.
Attach the matching `tests/logs/` files.

| # | Step | Command | Result |
| --- | --- | --- | --- |
| 1 | Checkers and detector behave (no board needed) | `tests/.venv/bin/python tests/selftest.py`, then `cd firmware && pio test -e native` | Pass 12-07: selftest 17/17, host tests 44/44 |
| 2 | Build all envs, 0 warnings | `cd firmware && pio run -e app -e imu_bringup -e ble_bringup` | Pass 12-07: 3 envs, 0 warnings |
| 3 | Flash IMU bring-up, check acquisition | `pio run -e imu_bringup -t upload`, then `check_serial.py contract --stage imu` | Pass 12-05: 27/27 MUST |
| 4 | Window and dump | `check_serial.py dump` | Pass 12-07: 10/10 (`20261207-185404_dump.log`) |
| 5 | Teleplot visual check (A6, S3) | Teleplot panel, tilt the board on each axis | Pass 12-05 by eye; A6 also automated: az +1.01 g face up |
| 6 | Flash BLE bring-up, check the link | `pio run -e ble_bringup -t upload`, then `check_ble.py --serial auto` | Pass 12-05: 32/32, three runs |
| 7 | Phone checklist steps 1-8 | nRF Connect | Pass 12-05 on an iPhone (nRF Connect) |
| 8 | Flash the detection firmware, full contract | `pio run -e app -t upload`, then `check_serial.py contract`, `check_serial.py dump` and `check_serial.py fault` | Pass 12-07: contract 39/39 with 0 warnings, dump 10/10, fault 7/7 (`20261207-185343_contract.log`, `-185411_fault.log`) |
| 9 | All MUST scenarios | `check_serial.py scenario <name>` for each | Pass. 12-07 worn: `seizure` EVT 10.0 s after onset (`20261207-191255_seizure.log`), `short_shake` 0 EVT (one self-cancelled PRE), `rest` 0 alerts. `desk`, `walk`, `impacts` worn 12-05, and 0 events in the replays on the current detector |
| 10 | SHOULD scenarios | as above | 12-07 worn: `tonic_clonic` EVT 3.3 s after clonic onset, `cancel` 0 EVT through 30 s of jerking after the user cancel. `run` 0 events (12-05, after tuning). `brush`: vigorous brushing triggers, known limitation (4.3) |
| 11 | BLE against the final firmware, with live alert | `check_ble.py --serial auto --live 120` | Pass 12-07: 33/33, EVT over BLE 12.6 s after the shake prompt (`20261207-192002_ble_live.log`) |
| 12 | Phone checklist steps 9-10 | nRF Connect | Pass 12-05: PRE -> EVT -> CLR on the phone, ACK, user CANCEL |
| 13 | LED and efficiency review (L, E) | review | LED patterns L1-L5 by eye 12-05, L6 automated (`led=` rises). Event-driven loop asleep between samples; detector hop about 6 ms per second |
| 14 | Enclosure and PDF (M) | look / review | Pass 12-07: case printed from `case/` on a 22 mm strap, board and LiPo inside, status LED visible through the LED window, reset hole aligned; one-page report in `docs/report/` |
