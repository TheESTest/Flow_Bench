"""Run the flow bench:  python -m flowbench [--simulate | --demo] [--windowed] [--config PATH]"""

from __future__ import annotations

import argparse
import dataclasses
import time
import tkinter as tk
from pathlib import Path

from .app import FlowBenchApp
from .hub import Hub
from .link import EspLink, Simulator
from .settings import Settings

DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "config.yaml"


def main() -> None:
    ap = argparse.ArgumentParser(prog="flowbench", description=__doc__)
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG, help="path to config.yaml")
    ap.add_argument("--simulate", action="store_true",
                    help="no hardware: generate realistic fake readings")
    ap.add_argument("--demo", action="store_true",
                    help="like --simulate, but opens with a sample pressure-drop test already recorded")
    ap.add_argument("--windowed", action="store_true", help="don't go fullscreen")
    ap.add_argument("--port", help="serial port, overrides config.yaml (default: find the board)")
    args = ap.parse_args()

    simulated = args.simulate or args.demo
    settings = Settings(args.config, "state_sim.json" if simulated else "state.json")
    ser = settings.cfg.get("serial") or {}
    port = args.port or ser.get("port") or "auto"
    hub = Hub(settings.cfg, args.config.resolve().parent, settings.cfg["recording"]["output_dir"])

    if simulated:
        # Fake data gets its own CSV folder too, so it can't be mistaken for a real run.
        rec = settings.cfg["recording"]
        rec["output_dir"] = str(Path(rec["output_dir"]).expanduser() / "simulated")
        # The simulated venturi's true C comes from config.yaml, not from calibration state.
        truth = dataclasses.replace(settings.params(),
                                    venturi_c=settings.cfg["venturi"]["discharge_coefficient"])

        def make_link(on_sample, on_event):
            sim = Simulator(truth, on_sample, on_event)
            sim.enc_counts_per_rev = float((settings.cfg.get("swirl") or {}).get("counts_per_rev", 2400))
            return sim
        label = "DEMO · simulated data" if args.demo else "SIMULATOR"
    else:
        def make_link(on_sample, on_event):
            return EspLink(port, int(ser.get("baud", 921600)), on_sample, on_event,
                           i2c=settings.cfg.get("i2c_link"))
        label = "ESP32 · USB" if port == "auto" else f"ESP32 · {port}"

    root = tk.Tk()
    if args.windowed or not settings.cfg["display"].get("fullscreen", True):
        root.geometry("1280x800")
    else:
        root.attributes("-fullscreen", True)
    app = FlowBenchApp(root, settings, make_link, label, hub=hub, simulated=simulated)
    if args.demo:
        settings.state["zero"] = dict(Simulator.OFFSETS)   # as if ZERO had been pressed (not saved)
        app.load_demo(Simulator(truth, None, None).demo_test(), Simulator.DEMO_TEST)
        # The simulated vacuum on, so the live tiles move — after the simulator's start-up "boot"
        # has been handled, or that would (rightly) switch it back off.
        for c in app.relays.channels[:1]:
            root.after(1000, lambda ch=c["channel"]: app.relays.set(ch, True, time.monotonic()))
    root.mainloop()


if __name__ == "__main__":
    main()
