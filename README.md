# Flow Bench

Digital readout for Centurial's flow bench: the flow bench PCB (ESP32-S3) + Raspberry Pi 5
touchscreen, with test data shared and updates delivered through GitHub.

```
flowbench/
├── firmware/              the PCB's ESP32-S3 firmware (PlatformIO)
│   ├── platformio.ini
│   ├── src/main.cpp       every pin, sensor and command
│   ├── release/           the published images (tools/publish_release.py writes them)
│   └── flash_from_pi.sh   flash from the Pi, no PlatformIO needed
├── pi/                    Raspberry Pi 5 app (Python)
│   ├── config.yaml        flow source, plugs, motors, GitHub — edit this
│   ├── flowbench/
│   │   ├── physics.py     all the flow maths; read this when a number looks wrong
│   │   ├── link.py        ESP32 serial link + a simulator
│   │   ├── settings.py    config + calibration state
│   │   ├── recorder.py    3-second capture -> a recorded point
│   │   ├── session.py     tests, runs, repeat statistics, baseline comparison, saving
│   │   ├── relays.py      motor relays: keep-alive, never restart unasked
│   │   ├── hub.py         GitHub: data uploads, app updates, firmware flashing
│   │   ├── probe.py       bring-up: what the board can see
│   │   └── app.py         touchscreen UI
│   ├── tests/             77 tests: physics, sessions, relays, GitHub, full pipeline through the simulator
│   ├── install.sh         sets up a Pi in one command (see Set up the Pi)
│   └── flowbench.desktop  the desktop icon
├── release/manifest.json  what a bench's update installs: versions and checksums
├── tools/publish_release.py   build + publish a release (run on the PC)
└── WIRING.md              the breadboard prototype's wiring (Sep–Oct 2026), for reference
```

The test data every bench records goes to a separate, private repository,
**TheESTest/Flow_Bench_Data** (see *Updates and data sharing*).

## How it splits

**ESP32** (on the PCB) reads every sensor at 50 Hz and streams raw engineering units — Pa, V, °C,
A — as one JSON line per sample over the board's USB-C port. It does no flow maths, and it
switches the four motor relays, which drop out on their own if the Pi stops asking or the 12 V
supply goes.

**Pi** does everything else: zeroing, air density, MAF and venturi flow, correction to 28″,
atmospheric correction, pitot velocity, the UI, run comparison, recording and CSV, uploading the
data and installing updates. This is the part you iterate on.

**The flow measurement is the MAF** (Matt, 28 Sep), calibrated with orifice plugs. The test
pressure comes from the Honeywell in the PCB's socket, tapped into the main chamber just upstream
of the MAF. The PCB also carries the SDP810 for the pitot tube (`sensors: pitot:` in
`config.yaml`), four motor-current clamps, the on-board BME280 (plus an optional remote one on the
I²C port for the room air), the DS18B20 stream probe, a swirl-meter encoder input, and two stepper
outputs with limit switches. The venturi code stays, switched off under `sensors:`; with it back
on, `flow: primary:` picks which measures the flow and the other shows on a CHECK tile.

## Try it without hardware

Runs anywhere with Python 3.9+, including your laptop:

```bash
cd pi
pip install -r requirements.txt
python -m flowbench --simulate --windowed
```

The simulator is physically consistent: it inverts the same equations the bench uses, adds
sensor offsets for ZERO to remove, follows the lift and Intake/Exhaust you enter so a sweep
draws a real-looking curve, and switches to a plug's orifice flow during calibration. Its MAF
reads a percent or two off the venturi, as a real one will. On CONTROLS, its two stepper valves
have limit switches a little below where they start, so HOME, GO TO and the jogs all work. Its
swirl meter turns with the flow while a pump is on.

**`--demo`** does the same, but opens with a finished pressure-drop test already recorded, the
kind Pro Xe asked for: a turbo manifold run three times stock, three times after "Port 1"
(+5.5 %, a real gain) and twice after "Port 2" (+1 %, inside the run-to-run scatter). COMPARE
calls the first real and the second noise. Use it to show what a session looks like.

Simulated runs save to `~/flowbench_runs/simulated/` and keep their own zero and calibration
(`state_sim.json`), so they never touch the real bench's.

```bash
python -m pytest tests/        # 128 tests, ~15 s
```

## The board

The flow bench PCB (FB-PCB rev 1): an ESP32-S3-WROOM-1-N16R8, whose UART0 reaches the USB-C port
through a CP2102N (`/dev/ttyUSB0` on the Pi, a COM port on Windows). The CP2102N's DTR/RTS lines
drive EN and IO0, so it flashes without touching the BOOT or RESET buttons, and the link at
921600 baud carries the data. Every pin is a named constant at the top of
`firmware/src/main.cpp`, taken from the KiCad netlist.

| | |
|---|---|
| I²C (IO10/IO11, 400 kHz) | Honeywell 0x28 (socketed), SDP810 0x25, ADS1115s 0x48 (MAF), 0x49 (clamps 1–2), 0x4B (clamps 3–4, 12 V), BME280 0x76 on the board, a remote BME280 at 0x77 on the I²C port J42 |
| Motor relays | IO12–15 → J45; 10k pull-downs keep them off through any reset |
| Current clamps | SCT-013-030 into the four 3.5 mm jacks; ADS1115s paced by ALERT/RDY on IO4/IO5, RMS over 1 s |
| DS18B20 | IO8 → J43 |
| Encoder | IO41/42/48 (A, B, index) through a Schmitt buffer, counted by the pulse counter |
| Steppers | STEP/DIR/ENABLE on IO16/17/18 and IO21/38/47 through a 5 V buffer; limits on IO39/40 |
| Status LED | IO9: a slow blink when the main sensors answer, fast when one doesn't |

**Wiring the relay board:** jumper its trigger to **HIGH** (a low or floating input is then
off). It runs from the PCB's 5 V auxiliary supply, which comes from the 12 V barrel jack — so the
12 V adapter (1.5 A or more) must be plugged in for the motors and the MAF.

## Flash the ESP32

**From the Pi, the usual way:** SYSTEM → CHECK FOR UPDATES → **FLASH FIRMWARE**. It downloads the
release's image from GitHub, checks it, closes the app's link, flashes, and reconnects.

**From the Pi, by hand** (the app closed, or a board the app can't reach):

```bash
~/flowbench/firmware/flash_from_pi.sh             # the release's app image
~/flowbench/firmware/flash_from_pi.sh --factory   # the full image at 0x0: a blank or damaged board
python3 -m flowbench.hub flash                    # the newest release from GitHub
```

**From a PC with PlatformIO** (development):

```bash
cd firmware
pio run -t upload          # build + flash over the board's USB-C port
pio device monitor         # the JSON stream, at 921600 baud
```

The build uses arduino-esp32 3.3.11 through the pioarduino platform, pinned to one release in
`platformio.ini` (RAM 7.8 %, flash 5.8 %). On Windows run `pio` from PowerShell or cmd: the
pioarduino platform refuses to install its tools under Git Bash. The serial line also carries the
ESP32 ROM's own start-up text at 115200 baud after a reset; the app ignores anything that isn't
JSON.

## Checking a board

Ask the ESP32 what it can see (close the flow bench app first — one program holds the port):

```bash
cd ~/flowbench/pi && python3 -m flowbench.probe          # inventory + 5 s of readings
python3 -m flowbench.probe --watch                       # live, until Ctrl+C
```

It lists every sensor as `OK` or `--`, scans the I²C bus and names whatever answers (and what's
missing), then shows the readings in plain units: the 12 V supply, the MAF's 5 V reference, the
clamps, the limit inputs and the encoder count included.

## Set up the Pi

One command in a terminal on the Pi (Raspberry Pi OS with desktop, Pi 4 or Pi 5), as your normal
user:

```bash
curl -fsSL https://raw.githubusercontent.com/TheESTest/Flow_Bench/main/pi/install.sh | bash
```

`pi/install.sh` installs the packages with apt (Raspberry Pi OS blocks system-wide `pip`) and
esptool in `~/.venvs/esptool` for flashing. It clones this repository to `~/flowbench` (or updates
it), adds you to `dialout` for the serial port, and puts a **Flow Bench** icon on the desktop and in
the menu. It's safe to run again. Add `-s -- --autostart` after `bash` to start the app at power-up
too. Restart the Pi if it says to, then double-click the icon.

A GitHub token (next section) is needed only to upload test data. Never run the app with `sudo`:
the files it writes would belong to root, and updates couldn't replace them.

**The desktop icon** runs `run_flowbench.sh`, which won't start a second copy if the app is already
open (two copies would split the ESP32's data): it says so in a small window instead. It logs errors
to `~/flowbench_app.log`, since there's no terminal to show them. From a terminal:
`cd ~/flowbench/pi && python3 -m flowbench`.

**Use the labwc desktop:** `sudo raspi-config` → Advanced Options → Wayland → **W3 Labwc**, then
reboot. It's Raspberry Pi's current default. Under the older Wayfire desktop the mouse pointer
stutters over this app: measured on the bench Pi (19 Nov 2026) with the pointer moving fast, Wayfire
paused for up to 0.9 s, and labwc never longer than 82 ms.

The Pi 5 has a built-in real-time clock — fit the official RTC battery to the J5 connector and
recorded timestamps survive power-off with no network. No DS3231 needed.

## Before the first real run

1. **Put the real plug diameters in `config.yaml`**, replacing the five placeholders. They
   calibrate the MAF.
2. **If you use the venturi, put Matt's real dimensions in `config.yaml`.** The 50.8 / 30.5 mm
   values are placeholders. The throat must be sized for the flow: in simulation the
   placeholder throat hit 18.6 kPa of ΔP at 240 CFM, which no benchtop vac will drive.
3. **Check the test-pressure sign.** It should read positive on suction. If it doesn't, flip its
   `sign` in config rather than re-plumbing.
4. **Vac off → ZERO.** Stored in `state.json`, survives restarts.

## Using it

**Recording a point**

1. Set the valve and enter the lift with **− / +** (0.050″ steps), or tap the number for a keypad.
2. **RECORD.** It averages 3 seconds and shows *Recording — hold steady*. The point is whatever
   was set when you pressed RECORD.
3. The point lands in the table and the graph, and is saved. Move the valve, repeat. Recording
   the same lift again replaces the old point.

If the test pressure wanders more than 2 % during a recording, the status line says so and
suggests re-recording.

**M1–M4** switch the four vacuum motors through the relay board (`relays:` in `config.yaml`
names them; a bench with fewer motors lists fewer). Green means running. The buttons always
work, even mid-recording. A relay stays on only while the app is running and talking to the
ESP32, and only while the 12 V supply is there. If the ESP32 restarts, loses touch with the app,
or loses its 12 V, the motor goes off and stays off until you switch it on again — a motor never
restarts by itself. ZERO switches them off for you and waits for them to spin down; closing the
app switches them off.

**ALL**, beside the motor buttons, switches every motor on, one at a time half a second apart so
their starting currents don't add up on one circuit (`motors: stagger_seconds`). While any motor
runs, or is waiting its turn, it turns red and reads **ALL OFF**: one tap stops them all. CONTROLS →
PUMPS has **ALL PUMPS ON** and **ALL PUMPS OFF** too.

The status line's right end shows each running motor's current from its clamp. Above
`motors: overcurrent_a` (15 A) the status line warns that something may be choking the motor.

On a screen narrower than about 1650 px (a 7-inch touchscreen is 1280), M1–M4 go two by two,
Intake/Exhaust stack and the FLOW BENCH title makes way for the test's name, so RECORD stays on
screen.

**CONTROLS** opens a screen with one page for each part of the bench. **STOP ALL** at its top
switches every pump off and stops both valves, from any page. **SENSORS** in the header opens it
straight on the SENSORS page, as does tapping the link indicator (top right) or the readings at
the right end of the status line.

| Page | |
|---|---|
| **PUMPS** | M1–M4 with their clamp currents. Each says *running*, or what's wrong: *on, but no current* (pump unplugged, or the clamp isn't on its wire), *off, but current flowing* (relay stuck, or the clamp is on another motor's wire), or over the current limit. Also the 12 V supply, which the relays need. |
| **VALVES** | The two stepper valves (`steppers:` in `config.yaml`): the valve lift on J34/J35 with its limit switch on J46, and the bleed gate on J36/J37 with J47. **HOME** runs to the limit switch and zeroes there. Then **GO TO…** sends the valve to a position, and **TO LIFT** sends the valve-lift axis to the lift set on the main screen. **−/+** jog by the size selected; once homed, nothing moves outside `min`–`max`. **ENABLE / FREE** switches the driver; freeing it forgets the home, because the shaft can then be turned by hand. Each card shows its position, its step count, its limit switch and the driver's state. |
| **SWIRL** | The swirl meter's encoder on J44: RPM, direction, revolutions since **ZERO THE COUNT**, and index pulses. Set `swirl: counts_per_rev` to 4 × the encoder's PPR. |
| **SENSORS** | Every sensor and where it plugs in, each with a green, amber, red or grey dot: Honeywell, SDP810, MAF (signal, 5 V reference, its own air temperature), the on-board BME280 weather station, a remote BME280 on J42, the DS18B20 on J43, the 12 V and 3.3 V rails, the clamp ADCs, the limit switches, the encoder, and the USB and I²C links. **SCAN I²C BUS** names every device answering on the board's bus. |

The stepper settings in `config.yaml` (`steps_per_unit`, the travel, which end the switch is at,
the speeds) are **placeholders** until the valve mechanics are known. Check each axis by jogging a
known distance and measuring it. `limit_active: HIGH` suits a normally-closed switch: then a
broken wire reads as "at the switch", so the valve doesn't drive into its end stop.

While the swirl meter turns, each recorded point saves its RPM (`swirl_rpm` in the CSV). Each
homed valve's position is saved too (`valve_lift_in`, `bleed_gate_pct`).

**Pressure-drop testing** (manifolds, compressor housings, intakes): tap **ΔP**. The setpoint
becomes a target test pressure, and − / + step through 5, 10, 15, 20 and 28″ (`pressure_drop:` in
`config.yaml`); tap the number for any other. Set the gate until the test pressure is close to
the target and press RECORD. The graph is CFM against the test pressure actually measured, and
the CFM is at that pressure, not corrected to 28″. The point keeps the target as its label, so
runs compare point by point.

**Tests and runs**

- **TEST** holds the customer, part name, part number and notes, typed on an on-screen keyboard.
  They're saved with every point. **NEW TEST** starts another; **OPEN…** reopens a saved one to add
  runs, for instance the ported part next week against last week's stock baseline.
- **NEW RUN** names the next sweep: Stock, Port 1, … or any name. **REPEAT** runs the same setup
  again. Runs with the same name are repeats of each other. Without NEW RUN, the first RECORD
  starts "Run 1"; rename it later.
- Every run of the current type is drawn on the graph, one colour per name, as the average of its
  repeats with min–max bars.

**The four tabs**

| Tab | |
|---|---|
| **POINTS** | The run you're recording into. |
| **RUNS** | Every run in the test. Tap one, then **SHOW / HIDE** (hidden runs drop out of the graph and all statistics, for a bad repeat), **BASELINE**, **CONTINUE** (record into it again), **RENAME**, **DELETE**. |
| **COMPARE** | Each run against the baseline at every test point: baseline CFM, run CFM, Δ CFM, Δ %. With 2+ runs of each, the verdict says whether the change is **real** (bigger than the run-to-run scatter, Welch's t-test at 95 %) or **noise**. |
| **REPEAT** | For each run name: n, mean, min, max, σ and σ % at every point. Three repeats of the stock part are the honest measure of what difference the bench can resolve. |

**STD AIR** corrects every number to standard air (`standard:` in `config.yaml`), using the
temperature, pressure and humidity the bench records with every point. Use it to compare tests
from different days. At a fixed test pressure, flow through a part goes as 1/√density, so
standard-air CFM = CFM × √(ρ / ρ_std). **ACTUAL AIR** shows what was measured.

## Calibration

**CALIBRATE** → pick a plug → fit it → vac on → **START**. It settles for 3 s, averages 5 s, and
works out the MAF correction factor (and the venturi C, if the venturi reads) that would make the
bench agree with the plug's orifice flow. Run several plugs, then **APPLY**: it uses the mean.

The factor is a single number for the whole range. If the plugs need noticeably different
factors, the MAF isn't linear on this bench, and it needs a multi-point correction instead.

**If the plugs disagree by more than 3 %, it tells you — and the suspect is the plug, not the
bench.** Every plug calibration assumes a discharge coefficient (0.60 for a thin, sharp-edged
hole). A 3D-printed hole won't match that, and a 10 % error in Cd is a 10 % error in every
number the bench reports. The cheap fix is an orifice cut from shim stock, drilled and deburred,
captured in the printed carrier.

## What the numbers mean

| Tile | |
|---|---|
| **CFM @ 28″** (lift) | Flow corrected to the reference test pressure: `Q × √(28 / test)`. The industry number. "actual" under it is uncorrected. |
| **CFM @ TEST ΔP** (pressure drop) | Flow at the test pressure being measured. |
| · STD AIR | Either of the above, corrected to standard air density (see *Using it*). |
| **Test pressure** | Depression across the test piece, inH₂O. In pressure-drop mode, the target is under it. |
| **ROOM AIR** | Temperature, barometric pressure and humidity from the BME280: what the density and STD AIR corrections use. |
| **MAF SIGNAL** | The MAF's output voltage (about 1 V with no airflow), the 5 V rail it's referenced to, and its own air temperature. The numbers to watch while wiring or checking it. |

With a pitot fitted, ROOM AIR becomes **PITOT** (velocity from `√(2q/ρ)`, with Sensirion's
absolute-pressure correction for the SDP810; it saturates at ±500 Pa, about 100 ft/s). With the
venturi fitted, MAF SIGNAL becomes **CHECK**: the second flow source and its % difference.

The status line's right end shows the stream temperature: from a DS18B20 if fitted, otherwise
from the MAF's own thermistor.

## Where the data goes

Each test is a folder under `~/flowbench_runs`, rewritten after every point, so a crash or power
cut loses nothing:

```
2026-10-02_1430 Pro Xe Automotive - Turbo manifold/
    test.json            everything, for OPEN… to reload
    run01 Stock.csv      one CSV per run, for Excel
    run02 Stock.csv
    run03 Port 1.csv
```

Every CSV row carries the customer, part, part number, notes, run name and repeat number, the
point, both CFM figures (as measured and standard air), test pressure, pitot, room temperature,
pressure and humidity, stream temperature, and the raw values behind them, including the MAF
factor and venturi C in force, so a run stays interpretable after recalibrating.

## Updates and data sharing (GitHub)

Two repositories, as for the DIY Dyno:

| Repository | Visibility | Holds | A bench |
|---|---|---|---|
| **github.com/TheESTest/Flow_Bench** | public | the code, the firmware and the releases | installs updates from it, no token needed |
| **github.com/TheESTest/Flow_Bench_Data** | private | the test data every bench records | uploads to it, with its token |

The data is private because every test names a customer and a part. `hub: repo:` and
`hub: data_repo:` in `config.yaml` name the two; set `data_repo` to the same as `repo` to keep
everything in one repository, as before app 2.3 (the token then serves updates too).

**Data.** Each saved test is queued and uploaded in the background — when a new test starts, and
every 10 minutes while something is waiting — to `data/<bench id>/<test folder>/` in the data
repository: the same
`test.json` and run CSVs as on the Pi, one commit per upload. A test recorded with the network
down goes up later; the queue survives restarts. The bench id is the Pi's hostname plus a short
machine id, or whatever `hub: bench_id:` says. SYSTEM's TEST DATA section shows what's waiting and
the last problem; **UPLOAD NOW** sends it now.

**Updates.** At start-up the app checks `release/manifest.json` on GitHub. If the release is
newer than what's running, the status line says so and SYSTEM gets a dot. **SYSTEM** (top right)
opens *System and updates*, with a section for each part. Each says what's running here, what
GitHub has, and whether that's newer:

- **RASPBERRY PI APP.** **CHECK GITHUB** looks now. **INSTALL APP x.y.z** downloads every app file
  the release lists, checks each against its SHA-256 and that the Python compiles, keeps the old
  files in `pi/backups/`, then swaps the new ones in. `config.yaml` is never touched. **RESTART
  APP** makes it take effect.
- **ESP32 FIRMWARE.** **FLASH x.y.z FROM GITHUB** downloads the release's firmware, checks it
  (SHA-256, and that it's an ESP32-S3 image), and flashes it through the board's USB-C cable from
  this Pi. It refuses while a motor is on, a valve is moving or a recording is running. The board
  restarts with every relay off. When GitHub's firmware isn't newer than the board's, the button
  says **REFLASH** or **FLASH OLDER**, and asks before going back a version.
- **GITHUB** says whether this Pi has its token (below).

What happened with the last check, install, flash or upload shows at the bottom of the dialog.

Files come from the release's own commit, so pushing work in progress without publishing a
release can't break a bench's install.

**The token.** Only uploading needs one. Make a *fine-grained personal access token* (github.com →
Settings → Developer settings) for the one repository `TheESTest/Flow_Bench_Data`, with
**Contents: Read and write** and nothing else. On each Pi:

```bash
mkdir -p ~/.config/flowbench && nano ~/.config/flowbench/github_token    # paste it, save
chmod 600 ~/.config/flowbench/github_token
```

(or set `FLOWBENCH_GITHUB_TOKEN`). It's sent only to api.github.com, only for the data
repository, and never written into a log, a dialog or a data file. It can't touch the code. Anyone
with access to a bench can read it, and with it every bench's data, so when benches go to
customers, give each its own token (so one can be revoked alone).

A bench that uploaded into `TheESTest/Flow_Bench` before app 2.3 sends a test to the data
repository whole, the next time it's saved; `python3 -m flowbench.hub sync --all` sends every
saved test now. Its old token needs `TheESTest/Flow_Bench_Data` added to its repositories
(github.com → Settings → Developer settings → the token → Edit).

**From a terminal** (SSH, or a bench without its screen):

```bash
cd ~/flowbench/pi
python3 -m flowbench.hub status      # both repositories, bench id, token, what's waiting
python3 -m flowbench.hub check       # newer app or firmware on GitHub?
python3 -m flowbench.hub update      # install the newest app (then restart the app)
python3 -m flowbench.hub flash       # newest firmware -> the board (close the app first)
python3 -m flowbench.hub sync --all  # upload every saved test now
```

**Publishing a release** (on the PC): bump `__version__` in `pi/flowbench/__init__.py` and/or
`FW_VERSION` in `firmware/src/main.cpp`, commit, then

```bash
python tools/publish_release.py      # builds the firmware, writes the manifest, commits, pushes
```

Benches offer it at their next start-up or CHECK GITHUB.

## Firmware protocol

Samples, one per line:
```json
{"seq":1,"ms":1234,"hsc0":6967.2,"sdp":152.317,"maf_v":2.4312,"v5":4.996,"iat_v":1.6021,"v33":3.301,
 "baro":101325.0,"t_amb":22.41,"rh":44.8,"t_brd":27.03,"t_str":22.75,"ct1":8.12,"ct2":0.00,"ct3":0.00,
 "ct4":0.00,"v12":12.06,"rly":1,"lim":3,"enc":0,"encz":0,"pos1":0,"pos2":0,"mov":0,"st0":0,"flags":0}
```
Any number is `null` when its sensor is missing. `baro`/`t_amb`/`rh` come from the remote BME280
when one is plugged in, otherwise from the board's; `t_brd` is always the board's (how warm the
enclosure is). `ct1`–`ct4` are motor currents (A RMS over 1 s), `v12` the 12 V supply, `rly` the
relays (bit 0 = channel 1), `lim` the limit inputs as read (1 = open), `enc`/`encz` the encoder's
count and index pulses. `flags` is a bitfield of absent or faulty sensors (bit 8: no 12 V); the UI
turns it into plain English.

Commands: `PING`, `INFO` (inventory: firmware version, board, sensors found, 12 V), `SCAN` (the
I²C addresses that answer), `RATE <hz>`, `RELAY <1-4> ON|OFF`, `ENC ZERO`, and for the steppers
`ENA <1-2> <0|1>`, `MOVE <1-2> <steps> <hz>`, `HOME <1-2> <+1|-1> <hz> [max steps]`, `STOP [1-2]`,
`LIMPOL <1-2> LOW|HIGH`; `DIAG` (bring-up: the clamp ADCs' interrupt and read counts); and `REBOOT`. A relay drops out 10 s after the last RELAY command
(`"reason":"timeout"`), and at once if the 12 V goes (`"reason":"12v_lost"`); `RELAY n ON` is
refused without 12 V. The app repeats ON every 3 s while it wants a motor running. A stepper move
stops when its limit switch closes; HOME zeroes the position there. ENABLE is passed through as a
raw level: check the driver's manual for which level enables it.

## Licensing

This code was written fresh from the physics (ISO 5167, ideal-gas humid air), not ported from
[DIY-Flow-Bench](https://github.com/DIY-Flow-Bench/DIY-Flow-Bench) — but it was written with
their GPLv3 source open for reference, and two things come from them directly: the MAF
polynomial coefficients (`mafdata.h`) and the 5 V supply-correction approach. It is **not** a
clean-room implementation. If this ships inside a product Matt sells, get a view on whether
those carry GPLv3 obligations with them before release.
