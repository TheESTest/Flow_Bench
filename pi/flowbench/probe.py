"""Bring-up probe: what can the ESP32 see right now?

    python3 -m flowbench.probe            # inventory + 5 s of live readings, over USB and I2C
    python3 -m flowbench.probe --watch    # keep going until Ctrl+C
    python3 -m flowbench.probe --link i2c # the I2C backup link alone (or --link usb)

Use it when bringing up a board and after connecting each sensor. It prints plain English, not
JSON. Close the flow bench app first: only one program can hold the serial port.
"""

from __future__ import annotations

import argparse
import math
import queue
import sys
import time
from pathlib import Path
from typing import Optional

from .link import EspLink
from .settings import Settings

DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "config.yaml"

FIELDS = [   # (key, label, unit, decimals)
    ("hsc0", "Honeywell     (test pressure)", "Pa", 1),
    ("hsc1", "Honeywell #2  (venturi dP)", "Pa", 1),
    ("sdp", "SDP810        (pitot)", "Pa", 3),
    ("baro", "Barometric", "Pa", 0),
    ("t_amb", "Ambient temp", "degC", 2),
    ("rh", "Humidity", "%RH", 1),
    ("t_brd", "Board temp    (on-board BME280)", "degC", 2),
    ("t_str", "Stream temp   (DS18B20)", "degC", 2),
    ("maf_v", "MAF signal", "V", 4),
    ("v5", "MAF 5 V reference", "V", 3),
    ("iat_v", "MAF thermistor (U23 AIN2)", "V", 3),
    ("v33", "3.3 V rail (U23 AIN3)", "V", 3),
    ("v12", "12 V supply", "V", 2),
    ("ct1", "Motor 1 current (CT1)", "A", 2),
    ("ct2", "Motor 2 current (CT2)", "A", 2),
    ("ct3", "Motor 3 current (CT3)", "A", 2),
    ("ct4", "Motor 4 current (CT4)", "A", 2),
]

FLAG_NAMES = {0: "Honeywell", 1: "Honeywell #2", 2: "SDP810", 3: "MAF ADC (ADS1115 U23)",
              4: "BME280/BMP280", 5: "humidity (BMP280 fitted)", 6: "DS18B20",
              7: "clamp ADC (ADS1115 U34/U35)", 8: "12 V supply"}

I2C_NAMES = {0x25: "SDP810 (pitot)", 0x28: "Honeywell (test pressure)", 0x48: "ADS1115 U23 (MAF)",
             0x49: "ADS1115 U34 (clamps 1-2)", 0x4B: "ADS1115 U35 (clamps 3-4, 12 V)",
             0x76: "BME280 (on the board)", 0x77: "BME280 (remote, on the I2C port)"}


def i2c_name(addr: int) -> str:
    return I2C_NAMES.get(addr, "unknown device")


def main() -> None:
    ap = argparse.ArgumentParser(prog="flowbench.probe")
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    ap.add_argument("--port")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--watch", action="store_true")
    ap.add_argument("--link", choices=("both", "usb", "i2c"), default="both",
                    help="test one link alone (default: both, as the app runs them)")
    args = ap.parse_args()

    settings = Settings(args.config)
    cfg = settings.cfg.get("serial") or {}
    port = args.port or cfg.get("port") or "auto"
    i2c = dict(settings.cfg.get("i2c_link") or {})
    if args.link == "i2c":
        i2c["enabled"] = True
    links = ("usb", "i2c") if args.link == "both" else (args.link,)
    # Sensors config.yaml says aren't fitted: listed as "not used" rather than as faults.
    unused = ({"SDP810"} if not settings.has_pitot else set()) | {"Honeywell #2"}
    q: "queue.Queue[tuple[str, dict]]" = queue.Queue()
    link = EspLink(port, int(cfg.get("baud", 921600)), lambda s: q.put(("s", s)), lambda e: q.put(("e", e)),
                   i2c=i2c, links=links)
    link.start()

    inventory, samples, scan, t_end = None, [], [], time.monotonic() + args.seconds + 3
    asked_again = False
    via: dict = {}
    where = {"both": "USB and the I2C backup link", "usb": "USB only", "i2c": "the I2C backup link only"}
    print(f"Listening on {where[args.link]}{'' if port == 'auto' or args.link == 'i2c' else f' ({port})'} ...")
    try:
        while args.watch or time.monotonic() < t_end:
            if inventory is None and samples and not asked_again and len(samples) > 100:
                link.send("INFO")      # the first INFO went while the board was still starting
                asked_again = True
            try:
                kind, msg = q.get(timeout=0.5)
            except queue.Empty:
                continue
            if kind == "e":
                t = msg.get("type")
                if t == "link":
                    name = str(msg.get("link", "usb")).upper()
                    state = "connected" if msg.get("link_up", msg.get("up")) else "not connected"
                    print(f"  {name}: {state} — {msg.get('msg')}")
                # The link asks for INFO when it opens; a "boot" means the ESP32 (re)started.
                elif t == "boot" or (t == "info" and inventory is None):
                    inventory = msg
                    show_inventory(msg, unused)
                    scan = []
                    link.send("SCAN")
                elif t == "scan":
                    scan.append(msg)
                elif t == "scan_done":
                    show_scan(scan, int(msg.get("mux") or 0))
            else:
                samples.append(msg)
                via[msg.get("_via", "usb")] = via.get(msg.get("_via", "usb"), 0) + 1
                if args.watch and len(samples) % 25 == 0:
                    show_readings(samples[-25:], compact=True, unused=unused)
    except KeyboardInterrupt:
        pass

    diag = None
    if samples and link.i2c is not None:
        link.send("DIAG")              # the I2C link's own counters, from the ESP32's side
        t_diag = time.monotonic() + 2.0
        while diag is None and time.monotonic() < t_diag:
            try:
                kind, msg = q.get(timeout=0.2)
            except queue.Empty:
                continue
            if kind == "e" and msg.get("type") == "diag":
                diag = msg
    link.stop()

    if not samples:
        print("\nNo samples arrived. Over USB: is the board's USB-C cable a data cable (lsusb should list a "
              "CP2102N), and is the flow bench app closed? Over I2C: is the backup link wired "
              "(TP13 -> pin 3, TP14 -> pin 5, TP12 -> pin 6) and I2C on?")
        sys.exit(1)
    if inventory is None:
        print("\n(no inventory line seen — send INFO or restart the ESP32)")
    show_readings(samples[-50:], settings=settings, unused=unused)
    show_links(via, diag)


def show_inventory(e: dict, unused: set = frozenset()) -> None:
    ct = e.get("ct") or [False, False]
    rows = [("Honeywell", e.get("hsc")), ("SDP810", e.get("sdp")), ("MAF ADC (ADS1115 U23)", e.get("ads")),
            ("Clamp ADC U34 (clamps 1-2)", ct[0]), ("Clamp ADC U35 (clamps 3-4, 12 V)", ct[1]),
            (f"Board BME280 ({e.get('env_board')})", e.get("env_board") not in (None, "none")),
            (f"Remote BME280 on the I2C port ({e.get('env_remote')})", e.get("env_remote") not in (None, "none")),
            ("DS18B20", e.get("ds18b20")), ("Encoder counter", e.get("enc"))]
    if "i2c_link" in e:   # firmware 2.1 and later
        rows.append((f"I2C backup link ({'Pi reading it' if e.get('i2c_active') else 'Pi not reading it'})",
                     e.get("i2c_link") and e.get("i2c_active")))
    chip = f" on {e['chip']}" if e.get("chip") else ""
    board = f" ({e['board']})" if e.get("board") else ""
    v12 = e.get("v12")
    supply = f"  ·  12 V supply {v12:.2f} V" if isinstance(v12, (int, float)) else "  ·  12 V supply not seen"
    relays = f"  ·  relays {e.get('rly', 0):04b}" if e.get("relays") else ""
    print(f"\nESP32 firmware {e.get('fw')}{board}{chip}  ·  {e.get('hz')} Hz  ·  {e.get('type')}{supply}{relays}")
    for name, ok in rows:
        state = "OK   " if ok else "--   "
        print(f"  {state}{name}{'   (not used: config.yaml sensors:)' if name in unused else ''}")


def show_scan(lines: list, mux: int = 0) -> None:
    print("\nI²C scan (what answers on the wires):")
    seen = set()
    for m in lines:
        addrs = m.get("addr") or []
        seen.update(addrs)
        found = "  ·  ".join(f"0x{a:02X} {i2c_name(a)}" for a in addrs) or "nothing"
        print(f"  {'bus':10s} {found}")
        if m.get("full"):
            print(f"  {'':10s} 16+ addresses answered: SDA is probably shorted to GND")
    missing = [f"0x{a:02X} {n}" for a, n in I2C_NAMES.items() if a not in seen and a != 0x77]
    if missing:
        print(f"  missing: {'  ·  '.join(missing)}")


def show_readings(samples: list, compact: bool = False, settings=None, unused: set = frozenset()) -> None:
    def mean(key):
        vals = [s[key] for s in samples if isinstance(s.get(key), (int, float)) and math.isfinite(s[key])]
        return sum(vals) / len(vals) if vals else None

    flags = 0
    for s in samples:
        flags |= int(s.get("flags") or 0)
    drops = sum(int(s.get("_dropped") or 0) for s in samples)

    skip = ({"hsc1"} if "Honeywell #2" in unused else set()) | ({"sdp"} if "SDP810" in unused else set())
    fields = [f for f in FIELDS if f[0] not in skip]
    if compact:
        # Volts at full precision (that's what you watch while probing with a meter), the rest to 0.1.
        parts = [f"{k}={mean(k):.{nd if u == 'V' else 1}f}" for k, _l, u, nd in fields if mean(k) is not None]
        print("  " + ("  ".join(parts) if parts else "(no sensor readings)"))
        return
    print(f"\nReadings (mean of last {len(samples)} samples):")
    for key, label, unit, nd in fields:
        v = mean(key)
        print(f"  {label:32s} {('%.*f' % (nd, v)) if v is not None else '—':>12} {unit if v is not None else ''}")
    if settings is not None and mean("iat_v") is not None:
        v33 = mean("v33")
        t = settings.maf_air_temp({"iat_v": mean("iat_v"), "v33": v33})
        if v33 is None or not 3.0 <= v33 <= 3.6:
            why = "(the 3.3 V rail reading is off: check R94 and U23 AIN3)"
        else:
            why = "(open or shorted: MAF not plugged in, or its pin 1 not wired)"
        print(f"  {'MAF air temperature':32s} {('%.2f' % t) if t is not None else '—':>12} "
              f"{'degC' if t is not None else why}")
    last = samples[-1]
    lim, enc, encz = last.get("lim"), last.get("enc"), last.get("encz")
    if lim is not None:
        limits = f"LIMIT1 {lim & 1}  LIMIT2 {(lim >> 1) & 1}"
        print(f"  {'Limit inputs (1 = open)':32s} {limits:>12}")
    if enc is not None:
        counts = f"{enc} / {encz}"
        print(f"  {'Encoder count / index pulses':32s} {counts:>12}")
    missing = [FLAG_NAMES[b] for b in FLAG_NAMES if flags & (1 << b) and FLAG_NAMES[b] not in unused]
    print(f"\nNot responding: {', '.join(missing) if missing else 'nothing — all sensors present'}")
    v5, v12 = mean("v5"), mean("v12")
    if v12 is not None and v12 < 10.5:
        print(f"\n⚠ The 12 V supply reads {v12:.2f} V. The MAF and the relays need 12 V from the barrel jack "
              "(1.5 A or more).")
    elif v5 is not None and not 4.9 <= v5 <= 5.1:
        print(f"\n⚠ The MAF's 5 V reference reads {v5:.2f} V, expected 5.00 V (LP2951, U24). Check the 12 V "
              "supply and U24.")
    if drops:
        print(f"Dropped samples: {drops}")


def show_links(via: dict, diag: Optional[dict]) -> None:
    """Which link the samples came over (each sample is counted once, on the link that delivered
    it first), and the I2C link's counters as the ESP32 sees them."""
    counts = "  ·  ".join(f"{n} over {k.upper()}" for k, n in sorted(via.items()))
    print(f"\nSamples: {counts}")
    d = (diag or {}).get("i2c")
    if isinstance(d, dict):
        print(f"I2C link (ESP32 side): {d.get('reads')} frames read by the Pi, {d.get('commands')} commands, "
              f"{d.get('rewinds')} resends, {d.get('bad_writes')} bad writes, {d.get('lost_bytes')} bytes lost, "
              f"{d.get('hz')} samples/s")


if __name__ == "__main__":
    main()
