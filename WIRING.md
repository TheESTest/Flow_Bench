# Flow Bench — Wiring

> **This is the breadboard prototype (Sep–Oct 2026), kept for reference.** The flow bench PCB
> (FB-PCB rev 1) replaces it: its pins are the named constants in `firmware/src/main.cpp` and the
> table in README "The board", and the KiCad project is the source for everything else. The
> pneumatics (§9) and the relay board's mains side (§12) still apply.

Raspberry Pi 5 + ESP32 (S3 or C5) + sensors. Every pin, every wire colour, every tube.

**Split of work.** The ESP32 does acquisition only: it reads every sensor on a fixed 50 Hz
clock and streams raw engineering units (Pa, V, °C, W) to the Pi. The Pi does all the flow
maths, the touchscreen UI, recording and CSV. Firmware stays small and stable; the Python on
the Pi is where you and Matt iterate.

**What's fitted (2 Oct):** the **MAF** measures the flow, and one pressure sensor
(**Honeywell #1**) measures the test pressure, from a tap in the main chamber just upstream of the
MAF. The pitot (SDP810) and the venturi's second Honeywell are gone. Their sections below are
marked *not fitted* and kept in case they come back. If they're still plugged in, no harm: the
software ignores them (`sensors:` in `config.yaml`).

```
                          ┌─────────── I²C bus (200 kHz) ────────────┐
 Honeywell #1 ── mux ch0 ─┤   BME280 ── ADS1115 ── TCA9548A          │
 (test pressure)          │             A0 ◄── MAF signal ÷2         │
                          │             A1 ◄── 5 V rail ÷2           │
                          │             A2 ◄── MAF air temperature   │
                          │             A3 ◄── 3.3 V rail            │
 Relay board IN1 ◄── GPIO 10 ────────────────────┐                   │
 DS18B20, PZEM (optional) ───────────────────────┤                   │
                                             ┌───┴───────────────────┴─┐     USB-C     ┌──────────────┐
                                             │   ESP32 DevKitC-1       ├──────────────►│ Raspberry    │── touchscreen
 12 V adapter ─────────► MAF pin 2           │   S3 or C5              │  data + power │ Pi 5         │
                                             └─────────────────────────┘               └──────────────┘
```

---

## 1. Colour code

Six colours, one meaning each. The rule that protects the hardware: **yellow is always 3.3 V, red is always 5 V.**
The Honeywells are rated 3.0–3.6 V and a 5 V wire on them ruins a $46 part.

| Colour | Meaning | Where it appears |
|---|---|---|
| ⚫ **Black** | GND (0 V) | every harness |
| 🟡 **Yellow** | **+3.3 V** — sensor supply | I²C bus, 1-Wire, level-shifter LV |
| 🔴 **Red** | **+5 V** | MAF reference, PZEM, level-shifter HV, Pi↔ESP32 power (alt link only) |
| 🟢 **Green** | Clock / data **out of** the ESP32 | I²C SCL · UART TX from ESP32 |
| 🔵 **Blue** | Data / data **into** the ESP32 | I²C SDA · UART RX into ESP32 |
| ⚪ **White** | Single-wire signals | 1-Wire DQ · MAF analog signal |

**+12 V has no colour in this scheme on purpose.** It exists in exactly one place — the
adapter's own lead to MAF pin 2 — and never touches the breadboard or the ESP32. Keep the
adapter's red/black pigtail and **wrap a "12 V" tag on the red lead** — red means 5 V
everywhere else, so the tag is what stops 12 V landing on the 5 V rail.

⚠ This scheme does **not** match the Qwiic / STEMMA QT cable convention (red = 3.3 V, yellow =
SCL). Don't use pre-made Qwiic cables on this bench — their red wire carries 3.3 V and their
yellow wire is a clock, the opposite of what those colours mean here. Build the harness from
your own wire.

---

## 2. ESP32 pin map

**The firmware supports two boards with identical sensor pins**, so this one table covers both:
the ESP32-S3-DevKitC-1-N32R16V in the BOM, and the ESP32-C5-DevKitC-1 on the bench. GPIO
numbers are printed on the silkscreen of both.

| ESP32 pin | Function | Wire | Goes to |
|---|---|---|---|
| **GPIO 8** | I²C SDA | 🔵 blue | I²C bus rail |
| **GPIO 9** | I²C SCL | 🟢 green | I²C bus rail |
| **GPIO 4** | 1-Wire DQ | ⚪ white | DS18B20 data |
| **GPIO 5** | UART1 TX | 🟢 green | level shifter LV1 → PZEM RX |
| **GPIO 6** | UART1 RX | 🔵 blue | level shifter LV2 ← PZEM TX |
| **GPIO 10** | relay channel 1 (vacuum) | ⚪ white, tagged "RELAY 1" | relay board IN1 (§12) |
| **3V3** | +3.3 V out | 🟡 yellow | +3.3 V rail |
| **5V** | +5 V (from USB) | 🔴 red | +5 V rail |
| **GND** | ground | ⚫ black | GND rail |
| **"USB" port** | native USB-CDC | — | Pi 5, any USB-A port |

**Where they are on the ESP32-C5-DevKitC-1** (Espressif user guide):
- **Left header (J1):** 3V3 · RST · 2 · 3 · 0 · 1 · **6** · 7 · **8** · **9** · **10** · 26 · 25 · **5V** · **GND**
- **Right header (J3):** GND · 11 · 12 · 24 · 23 · 15 · 27 · **4** · **5** · … · 28 · GND · 14 · 13 · GND

**Pins deliberately avoided:**
- **ESP32-S3 N32R16V:** GPIO 0, 3, 45, 46 (strapping), 19–20 (USB), 26–37 (octal flash + PSRAM —
  using these crashes the board), 47–48 (1.8 V domain on WROOM-2).
- **ESP32-C5:** GPIO 2, 3, 7, 25–28 (strapping), 13–14 (USB), 11–12 (debug UART), 16–22 (flash,
  not on the headers). Per the C5 datasheet §2.3.4. GPIO 4 and 5 are also its pad-JTAG pins;
  that's unused, because JTAG runs over USB by default.

Both DevKitCs have two USB-C ports. Plug the **Pi into the one labelled "USB"** (the chip's native
USB: GPIO 19/20 on the S3, 13/14 on the C5).
The one labelled **"UART"** carries the firmware's human-readable debug log at 115200 baud —
plug a laptop in there while the Pi is connected and you can watch both at once.

---

## 3. Raspberry Pi 5 ↔ ESP32

### Recommended: one USB-C cable

ESP32 **"USB"** port → Pi 5 USB-A. That's the whole link. It carries power for the ESP32 and every
sensor, plus the data. The Pi sees it as `/dev/ttyACM0`. No wires to colour — which is the
point: no TX/RX swaps, no ground loops, no header pins consumed.

### Alternative: hard-wired 4-wire harness

**ESP32-S3 only** — the C5 has two UARTs and both are taken (debug log, PZEM). Use this if a
USB cable is awkward inside an enclosure. Rebuild the firmware with `LINK_UART` defined (see
`firmware/platformio.ini`) and set `serial.port: /dev/ttyAMA0` in `config.yaml`.

| Wire | Pi 5 header pin | Pi signal | ESP32 pin |
|---|---|---|---|
| 🔴 red | **pin 2** | 5 V | **5V** |
| ⚫ black | **pin 6** | GND | **GND** |
| 🟢 green | **pin 10** | GPIO15 · RXD0 | **GPIO 15** (TX) |
| 🔵 blue | **pin 8** | GPIO14 · TXD0 | **GPIO 16** (RX) |

Both sides are 3.3 V logic — no level shifting. Enable the UART on the Pi by adding
`dtparam=uart0=on` to `/boot/firmware/config.txt` and rebooting. Link runs at 460 800 baud.

---

## 4. I²C bus — main segment

Run a four-rail bus strip (black / yellow / green / blue) down the breadboard and tap every
device off it.

| Device | Its pin | Wire | Notes |
|---|---|---|---|
| **TCA9548A** mux | VIN | 🟡 yellow | |
| | GND | ⚫ black | |
| | SDA | 🔵 blue | upstream side |
| | SCL | 🟢 green | upstream side |
| | A0, A1, A2 | ⚫ black | address **0x70** |
| | RST | 🟡 yellow | if not already pulled up on the board |
| **SDP810-500PA** *(not fitted)* | **pin 1** SCL | 🟢 green | bare pins, not breadboard pitch; see below |
| | **pin 2** VDD | 🟡 yellow | + 100 nF from pin 2 to pin 3, at the part |
| | **pin 3** GND | ⚫ black | |
| | **pin 4** SDA | 🔵 blue | address **0x25** |
| **BME280** (Adafruit) | VIN | 🟡 yellow | |
| | GND | ⚫ black | |
| | SCK | 🟢 green | = SCL |
| | SDI | 🔵 blue | = SDA · address **0x77** (clones are often 0x76 — firmware tries both) |
| **ADS1115** | VDD | 🟡 yellow | **powered at 3.3 V** — inputs stay below 2.5 V via the dividers |
| | GND | ⚫ black | |
| | SCL | 🟢 green | |
| | SDA | 🔵 blue | |
| | ADDR | ⚫ black | address **0x48** |

The breakout boards (mux, BME280, ADS1115) carry their own pull-ups, so the main segment needs
none added.

*Not fitted since 2 Oct; kept for reference.* **The SDP810 has bare pins, not a plug:** four 0.5 mm square pins at **2.0 mm pitch**, which
don't fit a 2.54 mm breadboard. Solder a lead to each pin and sleeve every joint in heat-shrink,
because at 2 mm apart bare joints short easily. Solder the 100 nF straight across pins 2 and 3,
which sit side by side. Keep the leads under ~30 cm.

**Which pin is which** (datasheet Figures 2 and 3): hold it with the pins up and the tube ports
down, and turn it so the pin row, which is off-centre, is on the side nearest you. Left to right
the pins are **SDA · GND · VDD · SCL** (pins 4, 3, 2, 1). The port under the left end is
**High (+)**, the right one **Low (−)**. The row is mirror-symmetric, so reversing it swaps VDD
and GND. Check twice before powering it.

**To confirm the ports** once it reads: a gentle puff into the High port reads positive. It tops
out at 500 Pa, and the sensor is rated for 1 bar, far above any breath.

**If you ended up with a BMP280** instead of a BME280: it wires identically. The firmware
detects it by chip ID, runs anyway, and flags that humidity is missing so the Pi can warn you
that density is being computed for dry air.

---

## 5. I²C bus — mux channel 0 (the test-pressure Honeywell)

Honeywell #1 sits on mux channel 0. **Honeywell #2 (channel 1) is not fitted** since 2 Oct: skip
its rows and its two pull-ups. (The mux was there because both Honeywells share address 0x28.
With one, it could sit straight on the main bus; the firmware doesn't support that yet.)

| Mux terminal | Honeywell pin | Wire | |
|---|---|---|---|
| **SD0** | #1 **pin 3** SDA | 🔵 blue | **+ 4.7 kΩ to 3.3 V** |
| **SC0** | #1 **pin 4** SCL | 🟢 green | **+ 4.7 kΩ to 3.3 V** |
| **SD1** | #2 **pin 3** SDA *(not fitted)* | 🔵 blue | **+ 4.7 kΩ to 3.3 V** |
| **SC1** | #2 **pin 4** SCL *(not fitted)* | 🟢 green | **+ 4.7 kΩ to 3.3 V** |
| 3.3 V rail | both **pin 2** Vsupply | 🟡 yellow | + 100 nF from pin 2 to pin 1, at each part |
| GND rail | both **pin 1** GND | ⚫ black | |
| — | pins 5–8 | — | NC — leave unconnected |

Pinout per Honeywell HSC datasheet Table 9 (DIP, I²C output). Pin 1 is marked on the package.

**The 4.7 kΩ pull-ups (two per channel) are not optional.** Most TCA9548A boards have no pull-ups on the
downstream channels, and the Honeywell datasheet requires at least 1 kΩ. Without them the
Honeywells simply don't answer. If your mux board *does* already have downstream pull-ups,
adding these is harmless — the parallel combination stays well above the 1 kΩ minimum.

---

## 6. MAF (A-Premium / Bosch 0280218067 pattern, 5-pin)

> **Pinout, checked against Bosch's HFM 5 datasheet** (function diagram, p. 57): 1 temperature
> sensor, 2 supply 8–17 V, 3 signal ground, 4 reference 5 V, 5 measurement signal. The A-Premium
> copies Bosch 0 280 218 067, which is an HFM 5. Inside the sensor, pin 1's thermistor runs to
> ground (pin 3), and **pin 4 is an input**: the 5 V you feed it powers the measuring bridge and
> the output amplifier. With no 12 V on pin 2 or no 5 V on pin 4, pin 5 outputs nothing.
>
> ⚠ Pinouts online with pin 1 = ground, pin 4 = "burn-off" and pin 5 = +12 V are for the
> 1990s hot-wire Audi MAF (S2, C4 S4/S6). That's a different sensor; don't use them here.

**Finding pin 1 with the socket's key filed off.** Pin 3 is the middle pin, so it's the same
whichever way round the plug goes; turning the plug over swaps 1↔5 and 2↔4, which puts 12 V on
the 5 V reference input. To find pin 1, with the MAF unplugged and unpowered, measure ohms from
the middle pin to each end pin. The end that reads about **2.0 kΩ at 25 °C** (1.7 kΩ at 30 °C,
2.4 kΩ at 20 °C) is **pin 1**; the far end is pin 5. Paint-pen it on the sensor and the plug. If
both ends read open, this unit has no thermistor: go by the numbers moulded beside the pins.

| MAF pin | Function | Wire | Goes to |
|---|---|---|---|
| **1** | air temperature (NTC to pin 3, 2.0 kΩ at 25 °C) | ⚪ white, tagged "T" | ADS1115 **A2**, + 10 kΩ from A2 to 3.3 V, + 100 nF from A2 to GND |
| **2** | +12 V supply | adapter red, **tagged "12 V"** | 12 V adapter + |
| **3** | ground | ⚫ black | GND rail **and** 12 V adapter − |
| **4** | +5 V reference (an input) | 🔴 red | 5 V rail (ESP32 **5V**) |
| **5** | flow signal: about 1 V with no airflow, rising with flow | ⚪ white | divider → ADS1115 **A0** |

**Bench hookup without the proper plug:** crimp a Bosch BDK 2.8 female terminal onto each of
the five wires, sleeve each in heat-shrink and push them straight onto the sensor's pins, by
the moulded numbers. Zip-tie the wires to the sensor so they can't be pulled off. Before
connecting 12 V, check each wire with a multimeter: continuity to its pin, and none touching
its neighbour. Fine for testing, not for a unit that ships.

**The 12 V adapter's negative must be tied to the system GND rail.** If it isn't, the MAF
signal floats relative to the ADC and the reading is meaningless.

**Two dividers into the ADS1115** (10 kΩ + 10 kΩ each, halves the voltage so 5 V becomes 2.5 V):

```
MAF pin 5  ──⚪── 10k ──┬── ADS A0          ESP32 5V ──🔴── 10k ──┬── ADS A1
                       ├── 10k ── GND                            ├── 10k ── GND
                       └── 100nF ── GND                          └── 100nF ── GND
```

A1 monitors the 5 V rail so the Pi can apply the same supply correction DIYFB used when they
fitted the polynomial.

**Air temperature from the MAF's own sensor** (pin 1, an NTC thermistor to pin 3):

```
3.3 V rail ──🟡── 10k ──┬── ADS A2          3.3 V rail ──🟡── ADS A3   (measures the rail itself)
MAF pin 1  ──⚪─────────┤
                        └── 100nF ── GND
```

At 25 °C A2 sits near 0.55 V. A3 lets the Pi work out the thermistor's resistance exactly,
whatever the 3.3 V rail really is. Not every HFM 5 has this sensor fitted: with the MAF
unplugged and unpowered, pin 1 to pin 3 should read about 2.4 kΩ at 20 °C or 1.7 kΩ at 30 °C
(Bosch table). Open circuit means it isn't fitted; leave pin 1 unconnected.

**Orientation:** the MAF is directional. The arrow on the housing points **with the airflow** —
toward the vacuum source on a suction bench.

**You need a 5.5 × 2.1 mm barrel-jack-to-screw-terminal adapter** for the 12 V supply — it's
not on the BOM yet.

---

## 7. DS18B20 air-temperature probe

| Probe lead | Function | Wire | Goes to |
|---|---|---|---|
| red | VDD | 🟡 yellow | 3.3 V rail |
| black | GND | ⚫ black | GND rail |
| yellow *(some probes: white)* | DQ | ⚪ white | ESP32 **GPIO 4** **+ 4.7 kΩ to 3.3 V** |

Probe lead colours vary by vendor — check the listing. The 4.7 kΩ pull-up on DQ is required.

**Heads-up:** the probe's *own* red lead is its supply and goes to **3.3 V** — join it to a
yellow wire. It's the one place a red wire on this bench isn't 5 V.

---

## 8. PZEM-004T motor power meter

### Low-voltage side (through the level shifter)

The PZEM's TTL side runs at 5 V; the ESP32 is 3.3 V and **not** 5 V tolerant. The BSS138 level
shifter from the BOM sits between them.

| From | Shifter | To | Wire |
|---|---|---|---|
| ESP32 3.3 V | **LV** | — | 🟡 yellow |
| ESP32 5V | **HV** | — | 🔴 red |
| GND rail | **GND** (both sides) | — | ⚫ black |
| ESP32 **GPIO 5** (TX) | **LV1 → HV1** | PZEM **RX** | 🟢 green |
| PZEM **TX** | **HV2 → LV2** | ESP32 **GPIO 6** (RX) | 🔵 blue |
| ESP32 5V | — | PZEM **5V** | 🔴 red |
| GND rail | — | PZEM **GND** | ⚫ black |

Modbus-RTU, 9600 baud, address 0x01 (factory default).

### Mains side

> ⚠ **Mains voltage.** Fused, enclosed, strain-relieved. No exposed terminals on the bench.

- PZEM **voltage terminals** → the vac motor's mains supply (live and neutral).
- Clamp the **CT around the live conductor only** of the vac's supply cord. Around both
  conductors it reads zero, because the currents cancel.
- The TTL side is optically isolated from mains, which is why the level-shifter side is safe
  to share a ground with the ESP32.

---

## 9. Pneumatics — tubes to sensor ports

| Sensor | Port | Connects to |
|---|---|---|
| **Honeywell #1** (mux ch0) — *test pressure* | Port 1 | **open to atmosphere** |
| | Port 2 | tap in the **main chamber**, just upstream of the MAF |

Honeywell output is proportional to **Port 1 − Port 2** (datasheet). Plumbed as above, it reads
positive on a suction bench.

**Where the tap goes.** In the chamber wall where the air is slow: the main chamber, where
Matt's manometer pickup was, between the test piece and the MAF. Not in the MAF's inlet duct, or
anywhere air streams fast past the hole: there the tap loses the air's velocity pressure, reads
low, and every CFM corrected to the test pressure comes out wrong. Drill the hole square to the
wall, flush on the inside, and deburr it.

**Which barb is Port 1?** Don't guess — test it. With the system running, draw gently on one
barb (mouth or syringe). If the reading goes **negative**, that's Port 1 (you lowered P1). Mark
it with a paint pen. If it still reads the wrong sign after plumbing, flip `sign` under
`channels:` in `config.yaml` rather than re-plumbing.

**Accuracy at low test pressure.** This Honeywell is the ±400 mbar part (the ±100 mbar one was
out of stock), so its datasheet accuracy limit, ±0.25 % of the 80 kPa span, is ±200 Pa
(±0.8 inH₂O) after ZERO. At 28″ that's ±2.9 % of the pressure, or ±1.4 % on CFM corrected to
28″, since flow goes as the square root of pressure. At 5″, for pressure-drop testing, it's
±16 % of the pressure. Real parts are usually well inside the limit, and repeatability, which
run-to-run comparisons depend on, is better still. Check it against a manometer at 5″ and 28″ to
know the real figure. A ±100 mbar part would cut the error by four.

**Tubing:** the Honeywell's barbs are 1.93 mm (use 1/16″ ID); the bench tap is 1/8″, with a
barbed reducer between them.

### If the pitot or venturi come back (not fitted since 2 Oct)

- **Honeywell #2**, venturi ΔP: Port 1 to the venturi **inlet** tap (shared with Honeywell #1
  through a tee), Port 2 to the **throat** tap. The throat tap must be *at* the throat: a tap in
  the diverging section downstream reads only part of the ΔP, and the venturi equation stops
  applying.
- **SDP810**, pitot: High (+) to the pitot's **total** barb (air blown into it comes out of the
  tip hole), Low (−) to **static** (it comes out of the ring of side holes). Drawing on the
  High port reads negative. SDP810 barbs take 3/16″ ID tubing; the PerfectPrime PT6300's barbs
  are listed as 15/64″ (6 mm), but one buyer found its two barbs take different tubing (3/16″
  and 1/4″). Its K factor is 1.00 ±0.1 %.

---

## 10. Parts this wiring needs that the BOM doesn't have

| Part | Qty | Why |
|---|---|---|
| 4.7 kΩ resistor | 3 | 2 mux pull-ups (channel 0) + DS18B20 pull-up |
| 10 kΩ resistor | 5 | two 2:1 dividers + MAF temperature pull-up |
| 100 nF ceramic capacitor | 4 | decoupling at the Honeywell + 3 ADC filters |
| Half-size breadboard or perfboard | 1 | |
| 5.5 × 2.1 mm barrel → screw terminal | 1 | 12 V to the MAF |
| 5-pin MAF plug, VW/Audi D-shaped | 1 | mates with the A-Premium MAF (the Audi 4.2 V8 version of Bosch 0 280 218 067): **VW 1J0 973 775 A**. Chosen: **Dorman 645-924** (from ECS Tuning; housing with 18 AWG leads already fitted). Ballenger CONN-86017 is the same plug. It's the 38 mm-wide D-shaped plug with a red terminal lock inside. Before ordering in bulk, check the sensor: pin 1 to pin 5, centre to centre, should be about 19 mm (about 24 mm means the larger plug below). These don't fit: Bosch's generic HFM 5 plug 1 928 403 836 and Ballenger CONN-85990 / CONN-75990 (oval), the larger 43 mm D-shaped plug with a purple seal (sold as 4D0 973 725 or 1J0 973 705), and Ballenger CONN-75992 (a receptacle, the wrong gender). **Don't file the sensor's socket to fit another plug:** the D is the key that stops it going in upside down. For bench testing, loose 2.8 mm female terminals push straight onto the pins (see §6). Wire by pin number, not wire colour, and confirm pin 1 with the thermistor test (§6) |
| Closed plastic box for the relay board | 1 | its relay terminals carry bare 120 VAC (§12) |
| Barbed reducer 1/8″→1/16″ | 1 | bench tap → Honeywell |

A $10 resistor/capacitor assortment covers the first three rows.

---

## 11. Bring-up order

Do it in this order and each step isolates one problem. **Unplug the ESP32's USB-C while you
wire**, plug it back in, then ask the ESP32 what it sees:

```bash
cd ~/flowbench/pi && python3 -m flowbench.probe
```

Its I²C scan names every address that answers, so a part that's wired but at the wrong address
(an address pin not at GND) shows up there rather than just as `--`.

1. **ESP32 alone** on the Pi's USB. The probe prints the firmware version and chip, every sensor `--`.
2. **Add the I²C bus + ADS1115 + BME280.** `ADS1115` and `Env sensor (BME280)` turn `OK`;
   barometric pressure reads roughly 95–103 kPa depending on altitude and weather.
3. **Add the mux + Honeywell #1.** Both turn `OK`. With the ports open it reads near 0 Pa;
   the datasheet allows up to ±800 Pa (1 % of the 80 kPa span), and ZERO removes it.
4. **Add the MAF** (§6): find pin 1 first, 12 V last. With no airflow the probe's "MAF signal"
   reads about 1 V. Then the DS18B20 and PZEM if fitted.
5. **Relay board** (§12): trigger jumper on H first, then the low-voltage side, then the
   vacuum's mains wiring with its cord unplugged.
6. **Start the app**, `python3 -m flowbench`. Vac **off** → press **ZERO**.
7. Vac on, run a plug, check the test-pressure sign (§9).

**Measure every rail with a multimeter before connecting a sensor to it** — yellow must read 3.3 V,
red ~4.7–5.0 V. A diode on the DevKitC drops the USB 5 V slightly; that's normal and it's
what the A1 monitor is for.

---

## 12. Relay board — vacuum on/off (DIANN 30 A 4-channel, 5 V)

Channel 1 switches the vacuum; the app's **VACUUM** button drives it. Channels 2–4 are spare for
more motors (Matt: three now, up to five later). Each needs a GPIO added to `PIN_RELAY` in the
firmware and a line under `relays:` in `config.yaml`.

### First: set the trigger jumper to H

Each channel has a jumper for high- or low-level trigger. **It must be on H (high).** In low mode
the input sits at about 4.6 V (a buyer measured it), and that would damage the ESP32's 3.3 V
GPIO. To check: power the board (DC+ and DC−) with IN1 not connected, and measure IN1 to GND.
About 0 V is right; about 4.6 V means the jumper is on L.

### Low-voltage side

| Relay board | Wire | Goes to |
|---|---|---|
| DC+ | 🔴 red | 5 V rail |
| DC− | ⚫ black | GND rail |
| IN1 | ⚪ white, tagged "RELAY 1" | ESP32 **GPIO 10** (left header) |

Terminal names vary between batches; go by the silkscreen on your board.

The ESP32 drives IN1 high to switch on. GPIO 10 stays low through resets and flashing, so the
vacuum can't start by itself, and the firmware drops the relay 10 s after the app stops asking
for it (app closed or crashed, USB unplugged). After any interruption the vacuum stays off
until someone presses VACUUM again.

**If channel 1 clicks unreliably or not at all**, that's a known weakness of this board: one
buyer measured only ~3.2 V across its 5 V relay coils, and one relay wouldn't close. Our 5 V
rail is already a little under 5 V. The 12 V version of the board, powered from the MAF's 12 V
adapter, avoids it; check that its input triggers at 3.3 V before buying.

### Mains side (120 VAC) ⚠

**Unplug the vacuum before touching any of this.**

- The relay switches the **hot** wire only: black, and the narrow blade on the plug. Neutral
  (white) and ground (green) go straight through, uncut.
- Use the relay's **COM** and **NO** (normally open) terminals, so the vacuum is off whenever
  the relay isn't powered.
- 14 AWG wire for a motor of up to 15 A. Strain-relieve both cords where they enter the box.
- The relay terminals are bare mains. Put the board in a closed plastic box, with the
  low-voltage wires leaving on the side away from the mains wires.
- Leave the vacuum's own switch on: the relay is now its switch.
- The contacts are rated 30 A at 250 VAC. Matt's motors are about 15 A, with a brief surge at
  start-up.

For the units that ship, an enclosed, listed relay is a safer choice than a bare board in a
box. Worth settling with Matt before the production build.
