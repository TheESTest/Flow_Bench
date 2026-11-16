"""Touchscreen UI for the flow bench (Tkinter + matplotlib).

Workflow (Matt, 8 and 28 Sep meetings):
  set the valve, or the test pressure -> RECORD -> 3 s average -> the point lands in the
  table, the graph and the test's CSV -> move to the next point, repeat.

Organising (Zach at Pro Xe, 28 Sep): a *test* carries customer, part name, part number and
notes, and holds named *runs* (Stock, Port 1, ...). Runs overlay on one graph; COMPARE shows
each run's gain or loss against the baseline, and REPEAT shows the spread of repeated runs.
A run is either a valve-lift sweep or a pressure-drop sweep (flow vs test pressure). STD AIR
corrects every number to standard air density, so tests on different days compare.

Tkinter isn't thread-safe, so the link thread only drops messages on a queue and everything
that touches a widget happens in ``_tick`` on the main thread.
"""

from __future__ import annotations

import collections
import math
import os
import queue
import sys
import threading
import time
import tkinter as tk
import tkinter.font as tkfont
from tkinter import messagebox, ttk
from typing import Callable, Optional

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg  # noqa: E402
from matplotlib.figure import Figure  # noqa: E402

from . import __version__  # noqa: E402
from . import physics as ph  # noqa: E402
from .hub import Hub, HubError, flash as hub_flash, is_newer  # noqa: E402
from .link import find_port  # noqa: E402
from .recorder import SOURCE_NAME, average, make_point  # noqa: E402
from .relays import Relays  # noqa: E402
from .session import MODE_LABEL, MODES, FlowTest, Point, TestInfo, list_tests  # noqa: E402
from .settings import SOURCES, Settings  # noqa: E402

COL = {
    "bg": "#101615", "panel": "#18201e", "raised": "#212b29", "line": "#2c3836",
    "text": "#e3eae8", "muted": "#8fa09c", "accent": "#4fbfb2", "accent_ink": "#08201d",
    "warn": "#e8a13a", "bad": "#e0706f", "good": "#7cc47f",
}

# Run colours, in this fixed order: the reference categorical palette's dark steps, validated
# against the panel colour (all six checks pass). A colour belongs to a run name for the life
# of the test, never to its rank, so hiding a run doesn't repaint the others.
SERIES = ("#3987e5", "#d95926", "#199e70", "#c98500", "#d55181", "#008300", "#9085e9", "#e66767")
OVERFLOW = "#8fa09c"   # a 9th name and beyond share a neutral rather than a made-up hue

LinkFactory = Callable[[Callable[[dict], None], Callable[[dict], None]], object]


def _flag_table(source: str, pitot: bool = True, venturi: bool = True) -> list:
    """ESP32 health bits, most serious first: (bit, message, severity). What counts as
    serious depends on which sensor measures the flow, and which sensors are fitted at all
    (a removed sensor is "muted": never reported)."""
    maf = source == "maf"
    return [
        (1 << 8, "12 V supply off — the MAF and the motor relays need it", "bad" if maf else "warn"),
        (1 << 0, "Honeywell (test pressure) not responding — is it in its socket?", "bad"),
        (1 << 3, "MAF ADC (ADS1115) not responding — no MAF reading", "bad" if maf else "warn"),
        (1 << 1, "Honeywell #2 (venturi) not responding", "muted" if maf or not venturi else "bad"),
        (1 << 4, "No barometric sensor — using fallback baro and temperature", "warn"),
        (1 << 5, "BMP280 fitted, not BME280 — no humidity, assuming dry air", "warn"),
        (1 << 2, "SDP810 (pitot) not responding", "warn" if pitot else "muted"),
        (1 << 7, "Motor current sensing not responding", "warn"),
        (1 << 6, "DS18B20 not found", "muted"),
    ]


def _fmt(v: Optional[float], nd: int = 1) -> str:
    return "—" if v is None or not math.isfinite(v) else f"{v:,.{nd}f}"


def _ok(v) -> bool:
    return v is not None and math.isfinite(v)


def _pick_font_family(root: tk.Tk) -> str:
    available = set(tkfont.families(root))
    for fam in ("DejaVu Sans", "Segoe UI", "Helvetica Neue", "Arial"):
        if fam in available:
            return fam
    return "TkDefaultFont"


class FlowBenchApp:
    def __init__(self, root: tk.Tk, settings: Settings, make_link: LinkFactory, source_label: str,
                 hub: Optional[Hub] = None, simulated: bool = False):
        self.root = root
        self.settings = settings
        self.cfg = settings.cfg
        self.source_label = source_label
        # The GitHub hub: data sharing and updates. Simulated data is never uploaded.
        self.hub = hub
        self.simulated = simulated
        self.update_info: Optional[dict] = None     # the last update check's result
        self.hub_busy = False                       # one hub job at a time
        self._next_sync_at = time.monotonic() + 60.0
        self.system_dialog: Optional["SystemDialog"] = None
        self.flashing = False                       # the board is being flashed: no relays, no records
        self._make_link = make_link
        motors = self.cfg.get("motors") or {}
        self.overcurrent_a = float(motors.get("overcurrent_a", 15.0))
        self._overcurrent_warned_at = 0.0
        self.source = settings.flow_source
        self.has_pitot, self.has_venturi = settings.has_pitot, settings.has_venturi
        # The cross-check flow source, if one is fitted. None on a MAF-only bench.
        if self.source == "maf":
            self.other = "venturi" if self.has_venturi else None
        else:
            self.other = "maf"
        self.flags = _flag_table(self.source, self.has_pitot, self.has_venturi)
        self.q: "queue.Queue[tuple[str, dict]]" = queue.Queue()
        self.window: collections.deque = collections.deque(maxlen=600)   # ~12 s at 50 Hz
        self.capture: Optional[dict] = None
        self.link_up = False
        self.last_sample_at = 0.0
        self.inventory: dict = {}
        self.cal_results: list = []
        self.cal_dialog: Optional["CalibrationDialog"] = None
        self._status_hold_until = 0.0

        rec = self.cfg["recording"]
        self.test = FlowTest(rec["output_dir"])
        self.lift = 0.100
        self.lift_step = float(rec.get("lift_step", 0.050))
        self.lift_units = rec.get("lift_units", "in")
        targets = self.cfg.get("pressure_drop", {}).get("points_inh2o", [5, 10, 15, 20, 28])
        self.targets = sorted(float(v) for v in targets) or [28.0]
        self.target = self.targets[0]
        self.direction = tk.StringVar(value="Intake")
        mode = rec.get("default_mode", "lift")
        self.mode = tk.StringVar(value=mode if mode in MODES else "lift")
        self.std_air = tk.StringVar(value="std" if settings.pref("std_air", False) else "actual")
        self.tab = tk.StringVar(value="points")
        self.ref_label = f'{self.cfg["reference"]["test_pressure_inh2o"]:g}"'
        self.relays = Relays(lambda cmd: self.link.send(cmd), self.cfg.get("relays"))

        # Responsiveness. Live numbers refresh refresh_hz times a second, averaged over
        # live_window_seconds. A widget is only reconfigured when what it shows changes, and the
        # graph (the one slow thing: ~70 ms on the Pi) is redrawn only when its content changes,
        # just after the rest of the screen has updated.
        disp = self.cfg["display"]
        self._live_period = 1.0 / max(1.0, float(disp.get("refresh_hz", 10)))
        self._live_window = float(disp.get("live_window_seconds", 0.3))
        self._shown: dict = {}
        self._graph_key = None
        self._graph_pending = None

        self._build_styles()
        self._build_ui()

        self.link = make_link(lambda s: self.q.put(("s", s)), lambda e: self.q.put(("e", e)))
        self.link.start()
        self.link.hint(lift_in=self.lift, mode=self.mode.get(), target_inh2o=self.target)
        if self.relays.channels:
            self.link.hint(vac_on=False)      # the simulated vacuum waits for its relay, like the bench
        self.direction.trace_add("write", lambda *_: self.link.hint(direction=self.direction.get()))
        self.std_air.trace_add("write", lambda *_: self._on_std_air())
        self.tab.trace_add("write", lambda *_: self._show_tab())
        self._on_mode()
        self._show_tab()
        self._last_live = 0.0
        self.root.after(50, self._tick)
        if self.hub and self.hub.conf.get("check_updates", True):
            self.root.after(8000, lambda: self.check_updates(quiet=True))

    # ================================================================ styles
    def _build_styles(self) -> None:
        fam = _pick_font_family(self.root)
        self.f = {
            "hero": (fam, 56, "bold"), "big": (fam, 40, "bold"), "tile_lbl": (fam, 13, "bold"),
            "sub": (fam, 13), "body": (fam, 15), "btn": (fam, 18, "bold"), "rec": (fam, 24, "bold"),
            "small": (fam, 12), "lift": (fam, 36, "bold"), "title": (fam, 17, "bold"),
            "table": (fam, 13), "table_b": (fam, 13, "bold"), "hbtn": (fam, 13, "bold"),
            "key": (fam, 17, "bold"), "field": (fam, 16),
        }
        self.root.configure(bg=COL["bg"])
        st = ttk.Style(self.root)
        st.theme_use("clam")
        st.configure(".", background=COL["bg"], foreground=COL["text"], font=self.f["body"])
        st.configure("Panel.TFrame", background=COL["panel"])
        st.configure("Bg.TFrame", background=COL["bg"])
        for name, bg, fg, active in (
            ("TButton", COL["raised"], COL["text"], COL["line"]),
            ("Accent.TButton", COL["accent"], COL["accent_ink"], "#6fd3c7"),
        ):
            # width=0 means natural width; clam otherwise forces a minimum of 11 characters
            st.configure(name, background=bg, foreground=fg, borderwidth=0, focusthickness=2,
                         focuscolor=COL["accent"], padding=(18, 14), font=self.f["btn"], width=0)
            st.map(name, background=[("disabled", COL["panel"]), ("active", active)],
                   foreground=[("disabled", COL["muted"])])
        st.configure("Head.TButton", font=self.f["hbtn"], padding=(14, 8), width=0)
        # The selected button of a small Segmented: Accent's colours at Head's size.
        st.configure("HeadAccent.TButton", font=self.f["hbtn"], padding=(14, 8), width=0,
                     background=COL["accent"], foreground=COL["accent_ink"])
        st.map("HeadAccent.TButton", background=[("disabled", COL["panel"]), ("active", "#6fd3c7")],
               foreground=[("disabled", COL["muted"])])
        st.configure("Key.TButton", font=self.f["key"], padding=(4, 12), width=3)
        st.configure("Rec.TButton", background=COL["accent"], foreground=COL["accent_ink"],
                     borderwidth=0, padding=(28, 22), font=self.f["rec"], width=0)
        st.map("Rec.TButton", background=[("disabled", COL["panel"]), ("active", "#6fd3c7")],
               foreground=[("disabled", COL["muted"])])
        st.configure("Treeview", background=COL["panel"], fieldbackground=COL["panel"],
                     foreground=COL["text"], rowheight=32, borderwidth=0, font=self.f["table"],
                     bordercolor=COL["panel"], lightcolor=COL["panel"], darkcolor=COL["panel"])
        st.configure("Treeview.Heading", background=COL["raised"], foreground=COL["muted"],
                     font=self.f["small"], relief="flat", padding=(6, 8))
        st.map("Treeview", background=[("selected", COL["line"])])

    # ================================================================ layout
    def _build_ui(self) -> None:
        r = self.root
        r.title("Flow Bench")
        r.columnconfigure(0, weight=1)
        r.rowconfigure(5, weight=1)

        # --- header: title, the test, actions, link, quit
        head = tk.Frame(r, bg=COL["bg"])
        head.grid(row=0, column=0, sticky="ew", padx=20, pady=(14, 6))
        head.columnconfigure(1, weight=1)
        tk.Label(head, text="FLOW BENCH", bg=COL["bg"], fg=COL["text"], font=self.f["title"]).grid(
            row=0, column=0, sticky="w")
        self.lbl_test = tk.Label(head, text="", bg=COL["bg"], fg=COL["accent"], font=self.f["body"],
                                 anchor="w", cursor="hand2")
        self.lbl_test.grid(row=0, column=1, sticky="ew", padx=(22, 12))
        self.lbl_test.bind("<Button-1>", lambda _e: self._open_test())
        acts = tk.Frame(head, bg=COL["bg"])
        acts.grid(row=0, column=2, sticky="e", padx=(0, 18))
        self.btn_test = ttk.Button(acts, text="TEST", style="Head.TButton", command=self._open_test)
        self.btn_new = ttk.Button(acts, text="NEW RUN", style="Head.TButton", command=self._new_run)
        self.btn_zero = ttk.Button(acts, text="ZERO", style="Head.TButton", command=self._zero)
        self.btn_cal = ttk.Button(acts, text="CALIBRATE", style="Head.TButton", command=self._open_calibration)
        self.btn_sys = ttk.Button(acts, text="SYSTEM", style="Head.TButton", command=self._open_system)
        for i, b in enumerate((self.btn_test, self.btn_new, self.btn_zero, self.btn_cal, self.btn_sys)):
            b.grid(row=0, column=i, padx=3)
        self.lbl_link = tk.Label(head, text="● connecting…", bg=COL["bg"], fg=COL["warn"], font=self.f["small"])
        self.lbl_link.grid(row=0, column=3, sticky="e")
        # "✕" rather than "⏻": the Pi's DejaVu Sans has no power symbol.
        tk.Button(head, text="✕", command=self._quit, bg=COL["bg"], fg=COL["muted"], bd=0,
                  highlightthickness=0, activebackground=COL["raised"], activeforeground=COL["text"],
                  font=self.f["title"], cursor="hand2").grid(row=0, column=4, sticky="e", padx=(14, 0))

        # --- live tiles
        tiles = tk.Frame(r, bg=COL["bg"])
        tiles.grid(row=1, column=0, sticky="ew", padx=14)
        for i, w in enumerate((4, 3, 3, 3)):
            tiles.columnconfigure(i, weight=w, uniform="tile")
        self.t_cfm = self._tile(tiles, 0, "CFM", hero=True)
        self.t_test = self._tile(tiles, 1, "TEST PRESSURE")
        # Without a pitot or a second flow source, those two tiles show room air and the raw
        # MAF signal instead: what's useful when setting up and checking a MAF-only bench.
        self.t_pitot = self._tile(tiles, 2, "PITOT  ft/s" if self.has_pitot else "ROOM AIR")
        self.t_chk = self._tile(tiles, 3, "CHECK" if self.other else "MAF SIGNAL")

        # --- controls: test type, the point being set, direction, record
        ctl = tk.Frame(r, bg=COL["bg"])
        ctl.grid(row=2, column=0, sticky="ew", padx=20, pady=(12, 4))
        ctl.columnconfigure(4, weight=1)

        Segmented(ctl, [("lift", "LIFT"), ("pressure", "ΔP")], self.mode, vertical=True, small=True,
                  on_pick=self._pick_mode).grid(row=0, column=0, sticky="ns", padx=(0, 12))

        xp = tk.Frame(ctl, bg=COL["panel"])
        xp.grid(row=0, column=1, sticky="w")
        self.lbl_xname = tk.Label(xp, text="", bg=COL["panel"], fg=COL["muted"], font=self.f["tile_lbl"])
        self.lbl_xname.grid(row=0, column=0, columnspan=3, sticky="w", padx=14, pady=(8, 0))
        ttk.Button(xp, text="−", width=3, command=lambda: self._step_x(-1)).grid(row=1, column=0, padx=(10, 4), pady=10)
        self.lbl_x = tk.Label(xp, text="", width=6, bg=COL["panel"], fg=COL["text"],
                              font=self.f["lift"], cursor="hand2")
        self.lbl_x.grid(row=1, column=1)
        self.lbl_x.bind("<Button-1>", lambda _e: self._edit_x())
        ttk.Button(xp, text="+", width=3, command=lambda: self._step_x(+1)).grid(row=1, column=2, padx=(4, 10), pady=10)

        Segmented(ctl, [("Intake", "Intake"), ("Exhaust", "Exhaust")], self.direction).grid(
            row=0, column=2, padx=18)

        # One on/off button per motor relay. Never disabled: a motor's off switch must always work.
        self.relay_btns = {}
        rf = tk.Frame(ctl, bg=COL["bg"])
        rf.grid(row=0, column=3, sticky="ns", padx=(0, 18))
        rf.rowconfigure(0, weight=1)
        for i, c in enumerate(self.relays.channels):
            b = tk.Button(rf, command=lambda ch=c["channel"]: self._toggle_relay(ch), bd=0, relief="flat",
                          highlightthickness=0, font=self.f["btn"], padx=20, pady=8, cursor="hand2",
                          justify="center")
            b.grid(row=0, column=i, sticky="ns", padx=3)
            self.relay_btns[c["channel"]] = b
        self._style_relays()

        self.btn_record = ttk.Button(ctl, text="●  RECORD", style="Rec.TButton", command=self._record)
        self.btn_record.grid(row=0, column=4, sticky="nsew")

        # --- status line
        srow = tk.Frame(r, bg=COL["bg"])
        srow.grid(row=3, column=0, sticky="ew", padx=22, pady=(6, 4))
        srow.columnconfigure(0, weight=1)
        # Fixed requested widths (width=1 and fill, or a set number of characters), so changing
        # text never makes Tk re-lay-out the window.
        self.lbl_status = tk.Label(srow, text="Starting…", bg=COL["bg"], fg=COL["muted"], anchor="w",
                                   font=self.f["body"], width=1)
        self.lbl_status.grid(row=0, column=0, sticky="ew")
        self.lbl_env = tk.Label(srow, text="", bg=COL["bg"], fg=COL["muted"], font=self.f["small"],
                                width=40, anchor="e")
        self.lbl_env.grid(row=0, column=1, sticky="e", padx=(16, 0))

        # --- toolbar: air correction on the left, panel tabs on the right
        bar = tk.Frame(r, bg=COL["bg"])
        bar.grid(row=4, column=0, sticky="ew", padx=20, pady=(2, 6))
        bar.columnconfigure(1, weight=1)
        Segmented(bar, [("actual", "ACTUAL AIR"), ("std", "STD AIR")], self.std_air, small=True).grid(
            row=0, column=0, sticky="w")
        self.lbl_air = tk.Label(bar, text="", bg=COL["bg"], fg=COL["muted"], font=self.f["small"], anchor="w")
        self.lbl_air.grid(row=0, column=1, sticky="ew", padx=12)
        Segmented(bar, [("points", "POINTS"), ("runs", "RUNS"), ("compare", "COMPARE"), ("repeat", "REPEAT")],
                  self.tab, small=True).grid(row=0, column=2, sticky="e")

        # --- graph + panel
        bottom = tk.Frame(r, bg=COL["bg"])
        bottom.grid(row=5, column=0, sticky="nsew", padx=14, pady=(0, 14))
        bottom.columnconfigure(0, weight=5, uniform="bottom")
        bottom.columnconfigure(1, weight=4, uniform="bottom")
        bottom.rowconfigure(0, weight=1)

        gframe = tk.Frame(bottom, bg=COL["panel"])
        gframe.grid(row=0, column=0, sticky="nsew", padx=(6, 6))
        self.fig = Figure(figsize=(4, 3), dpi=100, facecolor=COL["panel"])   # grows to fill
        self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, master=gframe)
        self.canvas.get_tk_widget().configure(bg=COL["panel"], highlightthickness=0)
        self.canvas.get_tk_widget().pack(fill="both", expand=True, padx=6, pady=6)
        self.canvas.get_tk_widget().bind("<Configure>", self._on_graph_resize, add="+")

        panel = tk.Frame(bottom, bg=COL["panel"])
        panel.grid(row=0, column=1, sticky="nsew", padx=(6, 6))
        panel.rowconfigure(0, weight=1)
        panel.columnconfigure(0, weight=1)
        self.tabs = {name: tk.Frame(panel, bg=COL["panel"]) for name in ("points", "runs", "compare", "repeat")}
        for fr in self.tabs.values():
            fr.grid(row=0, column=0, sticky="nsew")
            fr.columnconfigure(0, weight=1)
            fr.rowconfigure(1, weight=1)
        self._build_points_tab(self.tabs["points"])
        self._build_runs_tab(self.tabs["runs"])
        self._build_compare_tab(self.tabs["compare"])
        self._build_repeat_tab(self.tabs["repeat"])

        r.bind("<Escape>", lambda _e: r.attributes("-fullscreen", False))
        r.bind("<Control-q>", lambda _e: self._quit())

    def _tile(self, parent, col: int, label: str, hero: bool = False) -> dict:
        fr = tk.Frame(parent, bg=COL["panel"])
        fr.grid(row=0, column=col, sticky="nsew", padx=6, pady=6)
        lbl = tk.Label(fr, text=label, bg=COL["panel"], fg=COL["accent"] if hero else COL["muted"],
                       font=self.f["tile_lbl"], anchor="w")
        lbl.pack(fill="x", padx=16, pady=(12, 0))
        val = tk.Label(fr, text="—", bg=COL["panel"], fg=COL["text"],
                       font=self.f["hero" if hero else "big"], anchor="w", width=7 if hero else 8)
        val.pack(fill="x", padx=14)
        sub = tk.Label(fr, text="", bg=COL["panel"], fg=COL["muted"], font=self.f["sub"], anchor="w", width=1)
        sub.pack(fill="x", padx=16, pady=(0, 12))
        return {"lbl": lbl, "val": val, "sub": sub}

    def _caption(self, parent) -> tk.Label:
        lbl = tk.Label(parent, text="", bg=COL["panel"], fg=COL["muted"], font=self.f["small"],
                       anchor="w", justify="left")
        lbl.grid(row=0, column=0, sticky="ew", padx=12, pady=(8, 2))
        lbl.bind("<Configure>", lambda e: lbl.configure(wraplength=max(e.width - 8, 100)))   # wrap, never clip
        return lbl

    def _tree(self, parent, cols, tree: bool = False) -> ttk.Treeview:
        t = ttk.Treeview(parent, columns=[c for c, _h, _w in cols], selectmode="browse" if not tree else "none",
                         show="tree headings" if tree else "headings")
        for c, h, w in cols:
            t.heading(c, text=h, anchor="e")
            t.column(c, width=w, minwidth=w, anchor="e", stretch=True)
        if tree:
            t.column("#0", width=170, minwidth=140, stretch=True)
            t.heading("#0", text="", anchor="w")
        t.tag_configure("group", background=COL["raised"], font=self.f["table_b"])
        t.tag_configure("gain", foreground=COL["good"])
        t.tag_configure("loss", foreground=COL["bad"])
        t.tag_configure("dim", foreground=COL["muted"])
        t.grid(row=1, column=0, sticky="nsew", padx=6, pady=(0, 6))
        return t

    def _build_points_tab(self, fr) -> None:
        self.cap_points = self._caption(fr)
        self.tbl_points = self._tree(fr, (("pt", "Point", 76), ("dir", "Dir", 44), ("cfm", "CFM", 80),
                                          ("test", 'Test "', 64), ("pitot", "ft/s", 54), ("chk", "Check", 76)))
        self.tbl_points["displaycolumns"] = (["pt", "dir", "cfm", "test"] + (["pitot"] if self.has_pitot else [])
                                             + (["chk"] if self.other else []))

    def _build_runs_tab(self, fr) -> None:
        self.cap_runs = self._caption(fr)
        self.tbl_runs = self._tree(fr, (("show", "Show", 54), ("run", "Run", 150), ("mode", "Type", 110),
                                        ("pts", "Pts", 44), ("base", "Baseline", 80)))
        self.tbl_runs.column("run", anchor="w")
        self.tbl_runs.heading("run", anchor="w")
        btns = tk.Frame(fr, bg=COL["panel"])
        btns.grid(row=2, column=0, sticky="ew", padx=6, pady=(0, 8))
        for i, (text, cmd) in enumerate((("SHOW / HIDE", self._toggle_run), ("BASELINE", self._set_baseline),
                                         ("CONTINUE", self._continue_run), ("RENAME", self._rename_run),
                                         ("DELETE", self._delete_run))):
            ttk.Button(btns, text=text, style="Head.TButton", command=cmd).grid(row=0, column=i, padx=3)

    def _build_compare_tab(self, fr) -> None:
        self.cap_compare = self._caption(fr)
        self.tbl_compare = self._tree(fr, (("base", "Baseline", 80), ("run", "Run", 80), ("delta", "Δ CFM", 70),
                                           ("pct", "Δ %", 70), ("verdict", "Verdict", 84)), tree=True)

    def _build_repeat_tab(self, fr) -> None:
        self.cap_repeat = self._caption(fr)
        self.tbl_repeat = self._tree(fr, (("n", "n", 34), ("mean", "Mean", 70), ("lo", "Min", 64),
                                          ("hi", "Max", 64), ("sd", "σ", 54), ("cv", "σ %", 56)), tree=True)

    def _show_tab(self) -> None:
        self.tabs[self.tab.get()].tkraise()

    # ================================================================ main loop
    def _tick(self) -> None:
        now = time.monotonic()
        try:
            while True:
                kind, msg = self.q.get_nowait()
                if kind == "s":
                    self._on_sample(msg)
                elif kind == "call":
                    msg()                      # a background job's result, applied on this thread
                else:
                    self._on_event(msg)
        except queue.Empty:
            pass

        if self.capture:
            self._service_capture(now)
        elif now >= self._next_sync_at:
            self._next_sync_at = now + 60.0 * float(self.hub.conf.get("sync_minutes", 10)) if self.hub else now + 3600
            if self.hub and self.hub.conf.get("auto_upload", True):
                self.sync_data(quiet=True)
        if self.link_up:
            self.relays.tick(now)          # keeps wanted relays on; the ESP32 drops them otherwise
        if now - self._last_live >= self._live_period:
            self._last_live = now
            self._update_live(now)
            self._style_relays()
        self.root.after(40, self._tick)

    def _set(self, w, **kw) -> None:
        """configure() only when something actually changes: a redundant configure still costs
        Tk a redraw, and these run ten times a second."""
        key = tuple(sorted(kw.items()))
        if self._shown.get(str(w)) != key:
            self._shown[str(w)] = key
            w.configure(**kw)

    def _on_sample(self, s: dict) -> None:
        self.relays.on_sample(s)
        self.window.append(s)
        self.last_sample_at = s.get("_rx", time.monotonic())
        c = self.capture
        if c and c["t_start"] <= self.last_sample_at <= c["t_end"]:
            c["samples"].append(s)

    def _on_event(self, e: dict) -> None:
        t = e.get("type")
        note = self.relays.on_event(e)        # a motor switched off without the operator asking
        if t == "link":
            self.link_up = bool(e.get("up"))
            if not self.link_up:
                self._status(f"Link down — {e.get('msg', '')}. Retrying…", "bad")
        elif t in ("boot", "info"):
            self.inventory = e
            if t == "boot" and e.get("fw") != "sim" and not note:   # the simulator's "boot" isn't news
                self._status(f"ESP32 firmware {e.get('fw')} started — {self._inventory_text()}", "good")
            if self.system_dialog:
                self.system_dialog.refresh()
        elif t == "error" and not note:
            self._status(f"ESP32: {e.get('msg', 'error')}", "bad", hold=15.0)
        if note:
            self._status(note, "warn", hold=30.0)
            self._style_relays()

    def _inventory_text(self) -> str:
        e = self.inventory
        ct = e.get("ct") or []
        parts = ["Honeywell" if e.get("hsc") else "no Honeywell", "SDP810" if e.get("sdp") else "no SDP810",
                 "MAF ADC" if e.get("ads") else "no MAF ADC",
                 f"{e.get('env', 'no env')} ({e.get('env_src', 'board')})",
                 "clamps" if ct and all(ct) else "clamp ADC missing",
                 "DS18B20" if e.get("ds18b20") else "no DS18B20"]
        return ", ".join(parts)

    # ================================================================ live display
    def _std(self) -> bool:
        return self.std_air.get() == "std"

    def _recent(self, now: float, seconds: float) -> list:
        return [s for s in self.window if now - s.get("_rx", 0) <= seconds]

    def _update_live(self, now: float) -> None:
        stale = now - self.last_sample_at > 1.0
        if stale:
            self._set(self.lbl_link, text=f"● {'no data' if self.link_up else 'disconnected'}",
                      fg=COL["bad"] if not self.link_up else COL["warn"])
            for t in (self.t_cfm, self.t_test, self.t_pitot, self.t_chk):
                self._set(t["val"], text="—")
            return
        self._set(self.lbl_link, text=f"● {self.source_label}", fg=COL["good"])

        win = self._recent(now, self._live_window)
        if not win:
            return
        avg = average(win)
        inp = self.settings.inputs(avg)
        r = ph.compute(inp, self.settings.params())
        lift = self.mode.get() == "lift"
        k = r.density_k if self._std() else 1.0

        main = (r.flow_cfm_ref if lift else r.flow_acfm) * k
        self._set(self.t_cfm["val"], text=_fmt(main))
        if r.below_min_test:
            sub = "test pressure too low"
        elif not _ok(r.flow_acfm):
            sub = f"no {SOURCE_NAME[self.source]} reading"
        else:
            sub = SOURCE_NAME[self.source] + (f" · actual {_fmt(r.flow_acfm * k)}" if lift else "")
        self._set(self.t_cfm["sub"], text=sub)

        self._set(self.t_test["val"], text=_fmt(r.test_inh2o, 2))
        self._set(self.t_test["sub"], text="inH₂O" + ("" if lift else f' · target {self.target:g}"'))

        rh = f"{inp.rh_pct:.0f} %RH" if inp.rh_pct is not None else "RH n/a"
        if self.has_pitot:
            q = inp.pitot_q_pa
            self._set(self.t_pitot["val"], text=_fmt(r.pitot_fps, 0))
            self._set(self.t_pitot["sub"], 
                text=("SATURATED >500 Pa" if q is not None and abs(q) > 495 else f"q {_fmt(q, 1)} Pa"))
        else:
            self._set(self.t_pitot["val"], text=f"{inp.t_amb_c:.1f} °C")
            self._set(self.t_pitot["sub"], text=f"{inp.baro_pa / 100:.0f} hPa · {rh}")

        if self.other:
            other = ((r.maf_cfm_ref if lift else r.maf_acfm) if self.other == "maf"
                     else (r.cfm_ref if lift else r.acfm))
            other = other * k if _ok(other) else None
            self._set(self.t_chk["val"], text=_fmt(other))
            if other is not None and _ok(main) and main > 1:
                self._set(self.t_chk["sub"], text=f"{100 * (other / main - 1):+.1f} % vs {SOURCE_NAME[self.source]}")
            elif self.other == "maf":
                self._set(self.t_chk["sub"], text=f"{_fmt(inp.maf_v, 3)} V")
            else:
                self._set(self.t_chk["sub"], text=f"ΔP {_fmt(inp.venturi_dp_pa, 0)} Pa")
        else:   # MAF only: its raw signal, the 5 V it's referenced to, and its own air temperature
            self._set(self.t_chk["val"], text=f"{inp.maf_v:.3f} V" if inp.maf_v is not None else "—")
            t_maf = self.settings.maf_air_temp(avg)
            bits = ([f"5 V rail {inp.v5:.2f} V"] if inp.v5 is not None else []) + \
                   ([f"air {t_maf:.1f} °C"] if t_maf is not None else [])
            self._set(self.t_chk["sub"], text=" · ".join(bits) or "—")

        stream = f"stream {inp.t_stream_c:.1f} °C" if inp.t_stream_c is not None else ""
        # Motor currents from the clamps, one per relay channel, while a motor draws anything.
        amps = [(c, avg.get(f"ct{c['channel']}")) for c in self.relays.channels]
        mot = " ".join(f"M{c['channel']} {a:.1f} A" for c, a in amps if a is not None and a > 0.3)
        room = "" if not self.has_pitot else f"{inp.t_amb_c:.1f} °C · {inp.baro_pa / 100:.0f} hPa · {rh}"
        self._set(self.lbl_env, text=" · ".join(b for b in (room, stream, mot) if b))
        over = [(c, a) for c, a in amps if a is not None and a > self.overcurrent_a]
        if over and now - self._overcurrent_warned_at > 20.0:
            self._overcurrent_warned_at = now
            self._status("  ·  ".join(f"{c['name']} drawing {a:.1f} A (limit {self.overcurrent_a:g} A) — "
                                      "something may be choking it" for c, a in over), "bad", hold=15.0)

        if not self.capture and now >= self._status_hold_until:
            msg, sev = self._health(avg["flags"], r)
            self._status(msg or "Ready", sev or "muted", hold=0.0)

    def _health(self, flags: int, r: ph.FlowResult) -> tuple[str, str]:
        for bit, text, sev in self.flags:
            if flags & bit and sev in ("bad", "warn"):
                return text, sev
        if self.source == "venturi" and r.reverse_flow:
            return "Venturi ΔP is negative — flow reversed, or its tubes are swapped", "warn"
        return "", ""

    def _update_labels(self) -> None:
        lift = self.mode.get() == "lift"
        std = " · STD AIR" if self._std() else ""
        self.t_cfm["lbl"].configure(text=(f"CFM @ {self.ref_label}" if lift else "CFM @ TEST ΔP") + std)
        self.t_chk["lbl"].configure(text=f"CHECK: {SOURCE_NAME[self.other].upper()}" if self.other else "MAF SIGNAL")
        s = self.cfg["standard"]
        self.lbl_air.configure(text=(f"Corrected to {s['temperature_c']:g} °C, {s['pressure_pa'] / 100:.0f} hPa, "
                                     f"{s['rh_pct']:g} %RH" if self._std() else "As measured in today's air"))
        if lift:
            self.lbl_xname.configure(text=f"VALVE LIFT  {self.lift_units}")
            self.lbl_x.configure(text=f"{self.lift:.3f}")
        else:
            self.lbl_xname.configure(text="TARGET  inH₂O")
            self.lbl_x.configure(text=f'{self.target:g}"')
        info = self.test.info
        self.lbl_test.configure(text=info.title() if any((info.customer, info.part_name, info.part_number))
                                else "Untitled test — tap to add customer and part")

    def _on_std_air(self) -> None:
        self.settings.set_pref("std_air", self._std())
        self._update_labels()
        self._refresh_views()

    # ================================================================ motor relays
    def _toggle_relay(self, ch: int) -> None:
        if self.flashing:
            self._status("The board is being flashed — motors stay off until it restarts", "bad")
            return
        if not self.link_up:
            self._status("No connection to the ESP32 — can't switch the motor", "bad")
            return
        on = self.relays.toggle(ch, time.monotonic())
        self._status(f"{self.relays.name(ch)} {'on' if on else 'off'}", "good" if on else "muted")
        self._style_relays()

    def _style_relays(self) -> None:
        for ch, b in self.relay_btns.items():
            on = self.relays.is_on(ch)
            bg, fg = (COL["good"], COL["accent_ink"]) if on else (COL["raised"], COL["text"])
            self._set(b, text=f"{self.relays.name(ch).upper()}\n{'● ON' if on else '○ OFF'}", bg=bg, fg=fg,
                      activebackground=bg, activeforeground=fg)

    # ================================================================ test type and the point being set
    def _pick_mode(self, mode: str) -> None:
        if mode == self.mode.get() or self.capture:
            return
        run = self.test.current
        if run and run.points and run.mode != mode:
            if not messagebox.askyesno(
                    "Change test type", f"{self.test.run_title(run)} is a {MODE_LABEL[run.mode]} run.\n\n"
                                        f"Start a new {MODE_LABEL[mode]} run?"):
                return
            self.test.current = None          # the next RECORD starts a new run
        elif run and not run.points:
            run.mode = mode
        self.mode.set(mode)
        self._on_mode()

    def _on_mode(self) -> None:
        self.link.hint(mode=self.mode.get(), target_inh2o=self.target)
        self._update_labels()
        self._refresh_views()

    def _step_x(self, d: int) -> None:
        if self.mode.get() == "lift":
            self.lift = max(0.0, round(self.lift + d * self.lift_step, 4))
            self.link.hint(lift_in=self.lift)
        else:
            nxt = [t for t in self.targets if (t > self.target if d > 0 else t < self.target)]
            if nxt:
                self.target = nxt[0] if d > 0 else nxt[-1]
            else:
                self.target = max(1.0, self.target + 5 * d)
            self.link.hint(target_inh2o=self.target)
        self._update_labels()

    def _edit_x(self) -> None:
        if self.mode.get() == "lift":
            def done(v: float) -> None:
                self.lift = max(0.0, v)
                self.link.hint(lift_in=self.lift)
                self._update_labels()
            Keypad(self.root, f"Valve lift ({self.lift_units})", self.lift, done, self.f, decimals=3)
        else:
            def done(v: float) -> None:
                if v > 0:
                    self.target = v
                    self.link.hint(target_inh2o=self.target)
                    self._update_labels()
            Keypad(self.root, "Target test pressure (inH₂O)", self.target, done, self.f, decimals=1)

    # ================================================================ captures
    def _start_capture(self, kind: str, settle: float, duration: float,
                       on_done: Callable[[list], None]) -> None:
        now = time.monotonic()
        self.capture = {"kind": kind, "t_start": now + settle, "t_end": now + settle + duration,
                        "samples": [], "on_done": on_done}
        self._busy(True)

    def _service_capture(self, now: float) -> None:
        c = self.capture
        verb = {"record": "Recording", "zero": "Zeroing", "cal": "Calibrating"}[c["kind"]]
        if now < c["t_start"]:
            self._status(f"Settling… {c['t_start'] - now:.1f} s", "warn", hold=0.0)
        elif now < c["t_end"]:
            self._status(f"{verb} — hold steady… {c['t_end'] - now:.1f} s", "warn", hold=0.0)
        else:
            self.capture = None
            self._busy(False)
            c["on_done"](c["samples"])

    def _busy(self, busy: bool) -> None:
        state = ["disabled"] if busy else ["!disabled"]
        for b in (self.btn_record, self.btn_zero, self.btn_cal, self.btn_new, self.btn_test):
            b.state(state)
        if self.cal_dialog:
            self.cal_dialog.busy(busy)

    # ================================================================ record
    def _record(self) -> None:
        if self.flashing:
            self._status("The board is being flashed — wait for it to restart", "bad")
            return
        if time.monotonic() - self.last_sample_at > 1.0:
            self._status("No data from the ESP32 — check the USB cable", "bad")
            return
        # The point is whatever was set when RECORD was pressed, even if a button is touched
        # during the 3-second average.
        mode = self.mode.get()
        xval, direction = (self.lift if mode == "lift" else self.target), self.direction.get()
        self._start_capture("record", 0.0, float(self.cfg["recording"]["average_seconds"]),
                            lambda s: self._finish_record(s, mode, xval, direction))

    def _finish_record(self, samples: list, mode: str, xval: float, direction: str) -> None:
        run = self.test.current if self.test.current and self.test.current.mode == mode else None
        self._add_point(run, samples, xval, direction, mode)

    def _add_point(self, run, samples: list, xval: float, direction: str, mode: str,
                   save: bool = True, refresh: bool = True, quiet: bool = False) -> Optional[Point]:
        """Average a capture into a point on `run` (a new run if None), save, show."""
        p, r, err = make_point(self.settings, samples, xval, direction, mode)
        if err:
            self._status(err, "bad")
            return None
        if run is None:
            run = self.test.new_run(self.test.default_name(), mode)
        lift = mode == "lift"
        label, stab = p.label, p.stability_pct
        replaced = run.upsert(p)
        if refresh:
            self._refresh_views()        # tables at once; the graph follows a moment later
        if save:
            # A run's first point saves everything (tidies any abandoned empty run's file);
            # after that only this run's CSV changes.
            self._save(run if len(run.points) > 1 else None)
        if quiet:
            return p

        std = self._std()
        unit = f" {self.lift_units}" if lift else ""
        msg = (f"{self.test.run_title(run)}  ·  {label}{unit} → {_fmt(p.cfm(mode, std))} CFM"
               f"{' std air' if std else ''}{'  ·  replaced' if replaced else ''}  ·  saved")
        sev = "good"
        if not lift and abs(r.test_inh2o - xval) > 0.05 * xval:
            msg += f'  ·  ⚠ test pressure {r.test_inh2o:.1f}" vs target {label}'
            sev = "warn"
        if stab is not None and stab > float(self.cfg["recording"].get("unstable_pct", 2.0)):
            msg += f"  ·  ⚠ test pressure wandered {stab:.1f} % — re-record?"
            sev = "warn"
        self._status(msg, sev)
        return p

    def _save(self, only=None) -> None:
        try:
            folder = self.test.save(only)
        except OSError as e:
            self._status(f"Couldn't save the test: {e}", "bad", hold=30.0)
            return
        if self.hub and not self.simulated:
            self.hub.data.mark_dirty(folder)       # it goes to GitHub with the next sync

    def load_demo(self, specs: list, info: dict) -> None:
        """--demo: record a finished test up front, so the screens look like a real session."""
        self.test.info = TestInfo(**info)
        for spec in specs:
            run = self.test.new_run(spec["name"], spec["mode"])
            for x, d, samples in spec["points"]:
                self._add_point(run, samples, x, d, spec["mode"], save=False, refresh=False, quiet=True)
        self.test.current = None
        self.mode.set(specs[-1]["mode"])
        self._save()
        self._on_mode()
        self.tab.set("compare")
        self._status(f"Demo: {len(specs)} simulated runs loaded. RECORD adds more.", "warn", hold=30.0)

    # ================================================================ tests and runs
    def _open_test(self) -> None:
        if not self.capture:
            TestDialog(self)

    def test_changed(self) -> None:
        """Test details were edited."""
        if any(r.points for r in self.test.runs):
            self._save()
        self._update_labels()

    def new_test(self) -> None:
        self.test = FlowTest(self.cfg["recording"]["output_dir"])
        self._update_labels()
        self._refresh_views()
        self._status("New test started — the last one is saved", "muted")
        self._sync_soon()                            # the finished test goes to GitHub now

    def _sync_soon(self) -> None:
        if self.hub and self.hub.conf.get("auto_upload", True):
            self._next_sync_at = min(self._next_sync_at, time.monotonic() + 5.0)

    def open_test(self, folder) -> None:
        self._sync_soon()
        try:
            self.test = FlowTest.load(folder)
        except (OSError, ValueError, KeyError, TypeError) as e:
            self._status(f"Couldn't open that test: {e}", "bad")
            return
        if self.test.runs:
            self.mode.set(self.test.runs[-1].mode)
        self._on_mode()
        self.tab.set("runs")
        self._status(f"Opened {self.test.info.title()} — {len(self.test.runs)} runs. "
                     "NEW RUN adds to it.", "good")

    def _new_run(self) -> None:
        if not self.capture:
            NewRunDialog(self)

    def start_run(self, name: str, mode: str) -> None:
        run = self.test.new_run(name, mode)
        self.mode.set(mode)
        self._on_mode()
        what = "set the lift" if mode == "lift" else "set the test pressure"
        self._status(f"Started {self.test.run_title(run)} ({MODE_LABEL[mode]}) — {what}, press RECORD", "good")

    def _selected_run(self):
        sel = self.tbl_runs.selection()
        run = next((r for r in self.test.runs if str(r.id) == (sel[0] if sel else None)), None)
        if run is None:
            self._status("Tap a run in the list first", "warn")
        return run

    def _toggle_run(self) -> None:
        run = self._selected_run()
        if run:
            run.shown = not run.shown
            self._save()
            self._refresh_views()

    def _set_baseline(self) -> None:
        run = self._selected_run()
        if run:
            self.test.baseline = run.name
            self._save()
            self.tab.set("compare")
            self._refresh_views()

    def _continue_run(self) -> None:
        run = self._selected_run()
        if run and not self.capture:
            self.test.current = run
            self.mode.set(run.mode)
            self._on_mode()
            self._status(f"Recording into {self.test.run_title(run)} — a point at the same lift or "
                         "pressure replaces the old one", "good")

    def _rename_run(self) -> None:
        run = self._selected_run()
        if run:
            def done(name: str) -> None:
                if name:
                    self.test.rename_run(run, name)
                    self._save()
                    self._refresh_views()
            TextDialog(self.root, "Run name", run.name, done, self.f)

    def _delete_run(self) -> None:
        run = self._selected_run()
        if run and messagebox.askyesno("Delete run", f"Delete {self.test.run_title(run)} and its "
                                                     f"{len(run.points)} points? This can't be undone."):
            self.test.delete_run(run)
            self._save()
            self._refresh_views()

    # ================================================================ views
    def _refresh_views(self) -> None:
        self._fill_points()           # the tables cost about a millisecond each
        self._fill_runs()
        self._fill_compare()
        self._fill_repeat()
        self._schedule_graph()

    def _fill_points(self) -> None:
        t = self.tbl_points
        t.delete(*t.get_children())
        run = self.test.current
        mode = run.mode if run else self.mode.get()
        t.heading("pt", text="Lift" if mode == "lift" else "Target")
        t.heading("chk", text=SOURCE_NAME[self.other].capitalize() if self.other else "")
        if run is None:
            self.cap_points.configure(text="No run yet — the next RECORD starts one")
            return
        self.cap_points.configure(text=f"{self.test.run_title(run)}  ·  {MODE_LABEL[run.mode]}  ·  "
                                       f"{len(run.points)} points")
        std = self._std()
        for p in run.sorted_points():
            t.insert("", "end", values=(p.label, p.direction[:2], _fmt(p.cfm(mode, std)), _fmt(p.test_inh2o, 1),
                                        _fmt(p.pitot_fps, 0), _fmt(p.other_cfm(mode, std))))

    def _fill_runs(self) -> None:
        t = self.tbl_runs
        keep = t.selection()
        t.delete(*t.get_children())
        for run in self.test.runs:
            title = self.test.run_title(run) + ("  ●" if run is self.test.current else "")
            base = "★" if run.name == self.test.baseline_name(run.mode) else ""
            t.insert("", "end", iid=str(run.id), tags=() if run.shown else ("dim",),
                     values=("✓" if run.shown else "", title, MODE_LABEL[run.mode], len(run.points), base))
        if keep and t.exists(keep[0]):
            t.selection_set(keep[0])
        self.cap_runs.configure(text=f"{len(self.test.runs)} runs  ·  ● = recording into  ·  ★ = baseline. "
                                     "Tap a run, then a button." if self.test.runs else
                                     "Runs appear here as you record them.")

    def _fill_compare(self) -> None:
        t = self.tbl_compare
        t.delete(*t.get_children())
        mode = self.mode.get()
        std = self._std()
        base, n_base, groups = self.test.compare(mode, std)
        air = "standard air" if std else "today's air"
        if base is None or not groups:
            self.cap_compare.configure(text=f"Record runs with different names ({MODE_LABEL[mode]}) to compare "
                                            "them. The first one is the baseline unless you pick one in RUNS.")
            return
        self.cap_compare.configure(
            text=f"Baseline: {base} ({n_base} run{'s' if n_base > 1 else ''})  ·  {MODE_LABEL[mode]}  ·  {air}.\n"
                 "Verdict: real = a bigger change than run-to-run scatter (95 %); needs 2+ runs of each.")
        for gi, g in enumerate(groups):
            judged = [r["real"] for r in g["rows"] if r["real"] is not None]
            verdict = f"{sum(judged)}/{len(judged)} real" if judged else "repeat it"
            mp = g["mean_pct"]
            gid = t.insert("", "end", iid=f"g{gi}", open=True, tags=("group",),
                           text=f"{g['name']} ({g['runs']} run{'s' if g['runs'] > 1 else ''})",
                           values=("", "", "", f"{mp:+.1f} %" if mp is not None else "—", verdict))
            for row in g["rows"]:
                tag = "dim" if row["real"] is False else ("gain" if row["delta"] > 0 else "loss")
                v = {True: "real", False: "noise", None: "—"}[row["real"]]
                t.insert(gid, "end", tags=(tag,),
                         text=f"   {row['label']}{'  Ex' if row['direction'] == 'Exhaust' else ''}",
                         values=(_fmt(row["base"].mean), _fmt(row["mod"].mean), f"{row['delta']:+.1f}",
                                 f"{row['pct']:+.1f} %", v))

    def _fill_repeat(self) -> None:
        t = self.tbl_repeat
        t.delete(*t.get_children())
        mode = self.mode.get()
        std = self._std()
        groups = self.test.groups(mode)
        if not groups:
            self.cap_repeat.configure(text="Record the same run name more than once — REPEAT shows the "
                                           "spread at every point.")
            return
        self.cap_repeat.configure(text=f"Spread across runs with the same name  ·  {MODE_LABEL[mode]}  ·  "
                                       f"{'standard air' if std else 'today’s air'}. NEW RUN → REPEAT adds one.")
        for gi, (name, runs) in enumerate(groups.items()):
            gid = t.insert("", "end", iid=f"g{gi}", open=True, tags=("group",),
                           text=f"{name} ({len(runs)} run{'s' if len(runs) > 1 else ''})")
            for (d, _k), v in self.test.group_points(runs, mode, std).items():
                s = v["stats"]
                t.insert(gid, "end", text=f"   {v['label']}{'  Ex' if d == 'Exhaust' else ''}",
                         values=(s.n, _fmt(s.mean), _fmt(s.lo), _fmt(s.hi),
                                 _fmt(s.sd, 2) if s.n > 1 else "—", _fmt(s.cv_pct, 2) if s.n > 1 else "—"))

    # ================================================================ graph
    def _schedule_graph(self) -> None:
        """Ask for a graph redraw. Several requests in a row become one, and it runs just after
        the rest of the screen has repainted, so a new point shows in the table at once."""
        if self._graph_pending is None:
            self._graph_pending = self.root.after(30, self._graph_now)

    def _graph_now(self) -> None:
        self._graph_pending = None
        series = self._graph_series()
        key = (self.mode.get(), self._std(), tuple(series))
        if key != self._graph_key:          # nothing it shows has changed: skip the ~70 ms
            self._graph_key = key
            self._redraw_graph(series)

    def _on_graph_resize(self, e) -> None:
        # Fixed margins in pixels instead of tight_layout() on every redraw (which renders the
        # whole figure once more just to measure it). Re-set only when the canvas changes size.
        w, h = max(e.width, 100), max(e.height, 100)
        self.fig.subplots_adjust(left=min(0.3, 74 / w), right=1 - 14 / w, bottom=min(0.3, 56 / h),
                                 top=1 - 12 / h)
        self._graph_key = None
        self._schedule_graph()

    def _graph_series(self) -> list:
        """What the graph shows, as plain data: [(name, colour slot, direction, runs, baseline?,
        ((x, mean, min, max), ...)), ...]. Comparing it with the last draw says whether to redraw."""
        mode, std = self.mode.get(), self._std()
        groups = self.test.groups(mode)
        base = self.test.baseline_name(mode)
        out = []
        for name, runs in groups.items():
            pts = self.test.group_points(runs, mode, std)
            for d in ("Intake", "Exhaust"):
                rows = sorted((v for (dd, _k), v in pts.items() if dd == d), key=lambda v: v["x"])
                if rows:
                    out.append((name, self.test.color_slot(name), d, len(runs), name == base and len(groups) > 1,
                                tuple((v["x"], v["stats"].mean, v["stats"].lo, v["stats"].hi) for v in rows)))
        return out

    def _redraw_graph(self, series: list) -> None:
        ax = self.ax
        ax.clear()
        ax.set_facecolor(COL["panel"])
        for s in ax.spines.values():
            s.set_color(COL["line"])
        ax.tick_params(colors=COL["muted"], labelsize=10)
        lift, std = self.mode.get() == "lift", self._std()
        ax.set_xlabel(f"Valve lift ({self.lift_units})" if lift else "Test pressure (inH₂O)",
                      color=COL["muted"], fontsize=11)
        ax.set_ylabel((f"CFM @ {self.ref_label}" if lift else "CFM") + (", standard air" if std else ""),
                      color=COL["muted"], fontsize=11)
        ax.grid(True, color=COL["line"], linewidth=0.6)

        ends = []   # (y, x, label) of each line's last point, for direct labels
        for name, slot, d, n, is_base, rows in series:
            color = SERIES[slot] if slot < len(SERIES) else OVERFLOW
            xs = [r[0] for r in rows]
            ys = [r[1] for r in rows]
            label = (name + (f" ×{n}" if n > 1 else "") + ("  Ex" if d == "Exhaust" else "")
                     + ("  (baseline)" if is_base else ""))
            # 2 px lines, 8 px markers with a ring of panel colour so overlapping points separate.
            ax.plot(xs, ys, "-" if d == "Intake" else "--", color=color, linewidth=2, marker="o", markersize=8,
                    markeredgecolor=COL["panel"], markeredgewidth=1.5, label=label, zorder=3)
            if n > 1:   # min-max of the repeats
                ax.errorbar(xs, ys, yerr=[[r[1] - r[2] for r in rows], [r[3] - r[1] for r in rows]], fmt="none",
                            ecolor=color, elinewidth=1.2, capsize=4, alpha=0.9, zorder=2)
            ends.append((ys[-1], xs[-1], label.replace("  (baseline)", "")))

        if not ends:
            ax.text(0.5, 0.5, "Set the lift, press RECORD" if lift else "Set the test pressure, press RECORD",
                    transform=ax.transAxes, ha="center", va="center", color=COL["muted"], fontsize=13)
        else:
            if len(ends) >= 2:
                # Flow rises to the upper right, so the lower right is where there's no data.
                leg = ax.legend(facecolor=COL["panel"], edgecolor=COL["line"], labelcolor=COL["text"],
                                fontsize=10, loc="lower right")
                leg.get_frame().set_alpha(0.9)
            if len(ends) <= 4:
                self._direct_labels(ends)
        self.canvas.draw_idle()

    def _direct_labels(self, ends: list) -> None:
        """Name each line at its right-hand end, nudged apart so close lines don't collide."""
        ax = self.ax
        x0, x1 = ax.get_xlim()
        y0, y1 = ax.get_ylim()
        ax.set_xlim(x0, x1 + 0.16 * (x1 - x0))        # room for the labels
        # One line of 10 pt text plus a little air, in data units for this axes' real height.
        axes_px = max(ax.get_window_extent().height, 1.0)
        gap = 18.0 * self.fig.dpi / 100.0 / axes_px * (y1 - y0)
        placed = []
        for y, x, text in sorted(ends):
            if placed and y - placed[-1] < gap:
                y = placed[-1] + gap
            placed.append(y)
            ax.text(x + 0.02 * (x1 - x0), y, text, color=COL["text"], fontsize=10, va="center", zorder=4)

    # ================================================================ zero
    def _zero(self) -> None:
        running = self.relays.any_on()
        text = ("This switches the vacuum off, waits for it to spin down, then zeroes.\n\n"
                "Switch it back on afterwards." if running else
                "Turn the vacuum OFF and let the air settle.\n\nPress OK to zero.")
        if not messagebox.askokcancel("Zero the pressure sensors", text):
            return
        if running:
            self.relays.all_off(time.monotonic())
        self.link.hint(vac_on=False)
        self._start_capture("zero", 6.0 if running else 0.8, float(self.cfg["zero"]["capture_seconds"]),
                            self._finish_zero)

    def _finish_zero(self, samples: list) -> None:
        if not self.relays.channels:
            self.link.hint(vac_on=True)   # simulator only; with relays the operator restarts the vacuum
        if len(samples) < 10:
            self._status("Zero failed — not enough samples", "bad")
            return
        avg = average(samples)
        offsets = {s: (avg[s] if avg[s] is not None else 0.0) for s in SOURCES}
        self.settings.set_zero(offsets)
        self._status("Zeroed: " + ", ".join(f"{s} {offsets[s]:+.1f} Pa" for s in SOURCES), "good")

    # ================================================================ calibration
    def _open_calibration(self) -> None:
        if self.cal_dialog is None or not self.cal_dialog.winfo_exists():
            self.cal_results.clear()
            self.cal_dialog = CalibrationDialog(self)

    def run_plug(self, plug: dict) -> None:
        cal = self.cfg["calibration"]
        self.link.hint(plug=plug)   # the simulator switches to this plug's flow; hardware ignores it
        self._start_capture("cal", float(cal["settle_seconds"]), float(cal["capture_seconds"]),
                            lambda s: self._finish_plug(plug, s))

    def _finish_plug(self, plug: dict, samples: list) -> None:
        self.link.hint(plug=None)
        if len(samples) < 10:
            self._status("Calibration failed — not enough samples", "bad")
            return
        params = self.settings.params()
        inp = self.settings.inputs(average(samples))
        r = ph.compute(inp, params)
        if r.below_min_test:
            self._status("Calibration failed — test pressure too low", "bad")
            return
        d_m = float(plug["diameter_in"]) * 0.0254
        mdot_ref = ph.orifice_mass_flow(inp.test_pa, inp.baro_pa, r.rho_amb, d_m, float(plug["cd"]))
        # Each source that has a reading gets its own correction from the same plug.
        c_new = ph.calibrated_coefficient(params.venturi_c, mdot_ref, r.mass_kg_s) if r.mass_kg_s > 0 else None
        maf_new = None
        if r.maf_acfm and r.maf_acfm > 0:
            mdot_maf = r.maf_acfm / ph.M3S_TO_CFM * r.rho_amb
            maf_new = params.maf_factor * mdot_ref / mdot_maf
        if c_new is None and maf_new is None:
            self._status("Calibration failed — no flow reading from the MAF or the venturi", "bad")
            return
        ref_cfm = ph.correct_to_test_pressure(mdot_ref / r.rho_amb * ph.M3S_TO_CFM, inp.test_pa,
                                              params.ref_test_pressure_pa)
        res = {"plug": plug["name"], "ref_cfm": ref_cfm, "measured_cfm": r.flow_cfm_ref,
               "c": c_new, "maf_factor": maf_new}
        self.cal_results.append(res)
        if self.cal_dialog and self.cal_dialog.winfo_exists():
            self.cal_dialog.show_result(res)
        fix = f"MAF ×{maf_new:.3f}" if self.source == "maf" and maf_new else (f"C = {c_new:.4f}" if c_new else "")
        self._status(f"{plug['name']}: reference {ref_cfm:.1f} CFM, bench read {_fmt(r.flow_cfm_ref)} "
                     f"→ implies {fix}", "good")

    def apply_calibration(self) -> str:
        cs = [r["c"] for r in self.cal_results if r["c"]]
        mafs = [r["maf_factor"] for r in self.cal_results if r["maf_factor"]]
        c = sum(cs) / len(cs) if cs else None
        maf = sum(mafs) / len(mafs) if mafs else None
        self.settings.set_calibration(c, maf)
        main = mafs if self.source == "maf" else cs
        spread = 100 * (max(main) - min(main)) / (sum(main) / len(main)) if len(main) > 1 else 0.0
        parts = ([f"MAF × {maf:.3f}"] if maf else []) + ([f"venturi C = {c:.4f}"] if c else [])
        note = f"Applied {', '.join(parts)} from {len(self.cal_results)} plug(s)"
        if spread > 3.0:
            note += f".  ⚠ Plugs disagree by {spread:.1f} % — suspect the plug Cd, or a non-linear MAF"
        self._status(note, "warn" if spread > 3.0 else "good")
        self.cal_results.clear()   # they were computed against the old calibration
        return note

    # ================================================================ GitHub: data sharing and updates
    def _open_system(self) -> None:
        if self.system_dialog is not None and self.system_dialog.winfo_exists():
            self.system_dialog.lift()
        else:
            self.system_dialog = SystemDialog(self)

    def _background(self, job: Callable[[], object], done: Callable[[object, Optional[str]], None]) -> bool:
        """Run a hub job off the UI thread (network and esptool are slow); done(result, error)
        then runs back on the UI thread. One job at a time."""
        if self.hub_busy:
            return False
        self.hub_busy = True

        def work() -> None:
            try:
                res, err = job(), None
            except HubError as e:
                res, err = None, str(e)
            except Exception as e:          # a network hiccup must never take the bench down
                res, err = None, f"{type(e).__name__}: {e}"

            def finish() -> None:
                self.hub_busy = False
                done(res, err)
                if self.system_dialog is not None and self.system_dialog.winfo_exists():
                    self.system_dialog.refresh()
            self.q.put(("call", finish))

        threading.Thread(target=work, daemon=True, name="hub").start()
        if self.system_dialog is not None and self.system_dialog.winfo_exists():
            self.system_dialog.refresh()
        return True

    def sync_data(self, quiet: bool = False) -> None:
        """Upload saved tests to GitHub. Quiet: the automatic kind, which says nothing when there's
        nothing to do."""
        if not self.hub or self.simulated:
            return
        if not self.hub.data.pending():
            if not quiet:
                self._status("Nothing waiting to upload — every saved test is on GitHub", "good")
            return
        if not self.hub.has_token:
            if not quiet:
                self._status("Can't upload: this bench has no GitHub token (SYSTEM shows where it goes)", "warn", hold=20.0)
            return

        def done(res, err) -> None:
            if err:
                self.hub.data.state["last_error"] = err
                self._status(f"Upload to GitHub failed; it'll retry: {err}", "warn", hold=15.0)
            else:
                self.hub.data.state.pop("last_error", None)
                if res["files"] or not quiet:
                    self._status(f"Uploaded {res['tests']} test{'s' if res['tests'] != 1 else ''} to GitHub", "good")
        if not self._background(self.hub.data.sync, done) and not quiet:
            self._status("Busy with GitHub — try again in a moment", "warn")

    def check_updates(self, quiet: bool = False) -> None:
        if not self.hub:
            return
        board = None if self.simulated else self.inventory.get("fw")

        def done(res, err) -> None:
            if err:
                if not quiet:
                    self._status(f"Couldn't check for updates: {err}", "warn", hold=15.0)
                return
            self.update_info = res
            news = ([f"app {res['app_remote']}"] if res["app_newer"] else []) + \
                   ([f"firmware {res['fw_remote']}"] if board and res["fw_newer"] else [])
            self.btn_sys.configure(text="SYSTEM ●" if news else "SYSTEM")
            if news:
                self._status(f"Update on GitHub: {', '.join(news)} — tap SYSTEM to install", "warn", hold=20.0)
            elif not quiet:
                self._status("Up to date", "good")
        self._background(lambda: self.hub.updater().check(board), done)

    def install_update(self, then: Callable[[object, Optional[str]], None]) -> None:
        info = self.update_info

        def done(res, err) -> None:
            if err:
                self._status(f"Update not installed — nothing changed: {err}", "bad", hold=30.0)
            else:
                self._status(f"App {res['version']} installed — restart the app to use it", "good", hold=60.0)
            then(res, err)
        self._background(lambda: self.hub.updater().install_app(info["manifest"]), done)

    def flash_blocked(self) -> Optional[str]:
        """Why the board can't be flashed right now, or None."""
        if self.simulated:
            return "the simulator has no board to flash"
        if self.capture:
            return "a recording is running"
        if self.relays.any_on():
            return "a motor is on — switch it off first"
        if not (self.update_info and (self.update_info["manifest"].get("firmware") or {}).get("app")):
            return "check for updates first"
        return None

    def flash_firmware(self, then: Callable[[object, Optional[str]], None]) -> None:
        """Download the release firmware, then flash it over the link's USB port. The link is
        closed for the flash (esptool needs the port to itself) and reopened after."""
        why = self.flash_blocked()
        if why:
            self._status(f"Can't flash: {why}", "bad")
            then(None, why)
            return
        port = getattr(self.link, "device", None) or (find_port() or (None,))[0]
        if not port:
            self._status("Can't flash: no board found on USB", "bad")
            then(None, "no board found on USB")
            return
        manifest = self.update_info["manifest"]
        link = self.link
        self.flashing = True

        def job():
            path, offset, ver = self.hub.updater().fetch_firmware(manifest)
            link.stop()                       # release the port, then flash
            link.join(timeout=4.0)
            hub_flash(port, path, offset)
            return ver

        def done(ver, err) -> None:
            self.flashing = False
            self._restart_link()
            if err:
                self._status(f"Firmware not flashed: {err}", "bad", hold=30.0)
            else:
                self._status(f"Firmware {ver} flashed — the board is restarting", "good", hold=20.0)
                self.btn_sys.configure(text="SYSTEM")
            then(ver, err)
        if not self._background(job, done):
            self.flashing = False
            then(None, "busy with GitHub — try again in a moment")

    def _restart_link(self) -> None:
        if getattr(self.link, "is_alive", lambda: False)():
            return
        self.link_up = False
        self.link = self._make_link(lambda s: self.q.put(("s", s)), lambda e: self.q.put(("e", e)))
        self.link.start()

    def restart_app(self) -> None:
        """Start this program again in place: how an installed update takes effect."""
        self.relays.all_off(time.monotonic())
        self.link.stop()
        if hasattr(self.link, "join"):
            self.link.join(timeout=3.0)
        os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
        os.execv(sys.executable, [sys.executable, "-m", "flowbench", *sys.argv[1:]])

    # ================================================================ misc
    def _status(self, text: str, sev: str = "muted", hold: float = 10.0) -> None:
        """Show a status line. Explicit messages hold for `hold` seconds before the
        background health check is allowed to replace them."""
        self._set(self.lbl_status, text=text, fg=COL.get(sev, COL["muted"]))
        self._status_hold_until = time.monotonic() + hold

    def _quit(self) -> None:
        msg = "Close the flow bench app?" + ("\n\nThe vacuum will be switched off." if self.relays.any_on() else "")
        if messagebox.askokcancel("Quit", msg):
            self.relays.all_off(time.monotonic())
            self.link.stop()
            self.root.destroy()


# ==================================================================== widgets and dialogs
class Segmented(tk.Frame):
    """A row (or column) of buttons where exactly one is selected. Built from plain ttk
    buttons with swapped styles, because ttk radiobuttons can't hide their indicator
    reliably across themes. on_pick, if given, decides whether the choice is accepted."""

    def __init__(self, parent, options: list, variable: tk.StringVar, vertical: bool = False,
                 small: bool = False, on_pick: Optional[Callable[[str], None]] = None):
        super().__init__(parent, bg=COL["bg"])
        self.var = variable
        self.styles = ("HeadAccent.TButton", "Head.TButton") if small else ("Accent.TButton", "TButton")
        self.buttons = {}
        pick = on_pick or self.var.set
        for i, (value, label) in enumerate(options):
            b = ttk.Button(self, text=label, command=lambda v=value: pick(v))
            b.grid(row=i if vertical else 0, column=0 if vertical else i, sticky="nsew",
                   padx=0 if vertical else 2, pady=3 if vertical else 0)
            if vertical:
                self.rowconfigure(i, weight=1)
            self.buttons[value] = b
        self.var.trace_add("write", lambda *_: self._restyle())
        self._restyle()

    def _restyle(self) -> None:
        for value, b in self.buttons.items():
            b.configure(style=self.styles[0] if value == self.var.get() else self.styles[1])


def _modal(win: tk.Toplevel) -> None:
    try:
        win.wait_visibility()
        win.grab_set()
    except tk.TclError:
        pass


class Keypad(tk.Toplevel):
    """Numeric keypad — a touchscreen has no keyboard."""

    def __init__(self, master, title: str, initial: float, on_ok: Callable[[float], None], fonts: dict,
                 decimals: int = 3):
        super().__init__(master, bg=COL["bg"])
        self.title(title)
        self.on_ok = on_ok
        self.text = f"{initial:.{decimals}f}"
        self.resizable(False, False)
        self.transient(master)
        tk.Label(self, text=title, bg=COL["bg"], fg=COL["muted"], font=fonts["tile_lbl"]).grid(
            row=0, column=0, columnspan=3, pady=(14, 0))
        self.disp = tk.Label(self, text=self.text, bg=COL["panel"], fg=COL["text"], font=fonts["lift"],
                             width=8, anchor="e", padx=12)
        self.disp.grid(row=1, column=0, columnspan=3, padx=14, pady=10, sticky="ew")
        keys = ["7", "8", "9", "4", "5", "6", "1", "2", "3", ".", "0", "⌫"]
        for i, k in enumerate(keys):
            ttk.Button(self, text=k, width=4, command=lambda k=k: self._key(k)).grid(
                row=2 + i // 3, column=i % 3, padx=5, pady=5)
        ttk.Button(self, text="Cancel", command=self.destroy).grid(row=6, column=0, padx=5, pady=(8, 14), sticky="ew")
        ttk.Button(self, text="OK", style="Accent.TButton", command=self._ok).grid(
            row=6, column=1, columnspan=2, padx=5, pady=(8, 14), sticky="ew")
        self._fresh = True
        _modal(self)

    def _key(self, k: str) -> None:
        if self._fresh and k not in ("⌫",):
            self.text = ""
        self._fresh = False
        if k == "⌫":
            self.text = self.text[:-1]
        elif k == "." and "." in self.text:
            return
        elif len(self.text) < 6:
            self.text += k
        self.disp.configure(text=self.text or "0")

    def _ok(self) -> None:
        try:
            v = float(self.text or "0")
        except ValueError:
            return
        self.destroy()
        self.on_ok(v)


class TextDialog(tk.Toplevel):
    """On-screen keyboard for names and notes. A USB keyboard works in it too."""

    ROWS = ("1234567890", "qwertyuiop", "asdfghjkl'", "zxcvbnm,.-")

    def __init__(self, master, title: str, initial: str, on_ok: Callable[[str], None], fonts: dict):
        super().__init__(master, bg=COL["bg"])
        self.title(title)
        self.on_ok = on_ok
        self.resizable(False, False)
        self.transient(master)
        tk.Label(self, text=title.upper(), bg=COL["bg"], fg=COL["muted"], font=fonts["tile_lbl"]).grid(
            row=0, column=0, columnspan=10, sticky="w", padx=14, pady=(14, 4))
        self.var = tk.StringVar(value=initial)
        self.entry = tk.Entry(self, textvariable=self.var, font=fonts["title"], bg=COL["panel"], fg=COL["text"],
                              insertbackground=COL["text"], relief="flat", highlightthickness=0, width=44)
        self.entry.grid(row=1, column=0, columnspan=10, sticky="ew", padx=14, pady=(0, 10), ipady=10)
        self.entry.icursor("end")
        self.entry.focus_set()
        self.shift = not initial        # capitalise the first letter of a fresh entry
        self.keys = []
        for r, row in enumerate(self.ROWS):
            for c, ch in enumerate(row):
                b = ttk.Button(self, style="Key.TButton", command=lambda ch=ch: self._type(ch))
                b.grid(row=2 + r, column=c, padx=3, pady=3, sticky="nsew")
                self.keys.append((b, ch))
        last = tk.Frame(self, bg=COL["bg"])
        last.grid(row=6, column=0, columnspan=10, sticky="ew", padx=3, pady=3)
        last.columnconfigure(1, weight=1)
        self.btn_shift = ttk.Button(last, text="⇧", style="Key.TButton", command=self._toggle_shift)
        self.btn_shift.grid(row=0, column=0, padx=3)
        ttk.Button(last, text="space", style="Key.TButton", command=lambda: self._type(" ")).grid(
            row=0, column=1, sticky="ew", padx=3)
        for i, ch in enumerate("#/&()"):
            ttk.Button(last, text=ch, style="Key.TButton", command=lambda ch=ch: self._type(ch)).grid(
                row=0, column=2 + i, padx=3)
        ttk.Button(last, text="⌫", style="Key.TButton", command=self._back).grid(row=0, column=7, padx=3)
        btns = tk.Frame(self, bg=COL["bg"])
        btns.grid(row=7, column=0, columnspan=10, sticky="e", padx=14, pady=(8, 14))
        ttk.Button(btns, text="CLEAR", command=lambda: self.var.set("")).grid(row=0, column=0, padx=4)
        ttk.Button(btns, text="CANCEL", command=self.destroy).grid(row=0, column=1, padx=4)
        ttk.Button(btns, text="OK", style="Accent.TButton", command=self._ok).grid(row=0, column=2, padx=4)
        self.bind("<Return>", lambda _e: self._ok())
        self.bind("<Escape>", lambda _e: self.destroy())
        self._relabel()
        _modal(self)

    def _type(self, ch: str) -> None:
        if self.shift and ch.isalpha():
            ch = ch.upper()
            self.shift = False
            self._relabel()
        self.entry.insert("insert", ch)

    def _back(self) -> None:
        i = self.entry.index("insert")
        if i > 0:
            self.entry.delete(i - 1)

    def _toggle_shift(self) -> None:
        self.shift = not self.shift
        self._relabel()

    def _relabel(self) -> None:
        for b, ch in self.keys:
            b.configure(text=ch.upper() if self.shift else ch)
        self.btn_shift.configure(style="Accent.TButton" if self.shift else "Key.TButton")

    def _ok(self) -> None:
        v = self.var.get().strip()
        self.destroy()
        self.on_ok(v)


class TestDialog(tk.Toplevel):
    """Customer, part, part number and notes; and starting or reopening tests."""

    FIELDS = (("customer", "Customer"), ("part_name", "Part name"), ("part_number", "Part number"),
              ("notes", "Notes"))

    def __init__(self, app: FlowBenchApp):
        super().__init__(app.root, bg=COL["bg"])
        self.app = app
        f = app.f
        self.title("Test details")
        self.transient(app.root)
        self.columnconfigure(1, weight=1)
        tk.Label(self, text="TEST DETAILS", bg=COL["bg"], fg=COL["accent"], font=f["title"]).grid(
            row=0, column=0, columnspan=2, sticky="w", padx=18, pady=(16, 10))
        self.fields = {}
        for i, (key, label) in enumerate(self.FIELDS):
            tk.Label(self, text=label.upper(), bg=COL["bg"], fg=COL["muted"], font=f["tile_lbl"]).grid(
                row=1 + i, column=0, sticky="nw", padx=(18, 12), pady=8)
            b = tk.Button(self, anchor="w", justify="left", wraplength=560, width=40, bd=0, relief="flat",
                          bg=COL["panel"], fg=COL["text"], activebackground=COL["raised"],
                          activeforeground=COL["text"], font=f["field"], padx=14, pady=12, cursor="hand2",
                          command=lambda k=key, lab=label: self._edit(k, lab))
            b.grid(row=1 + i, column=1, sticky="ew", padx=(0, 18), pady=4)
            self.fields[key] = b
        self.lbl_where = tk.Label(self, text="", bg=COL["bg"], fg=COL["muted"], font=f["small"],
                                  justify="left", anchor="w", wraplength=700)
        self.lbl_where.grid(row=6, column=0, columnspan=2, sticky="ew", padx=18, pady=(10, 0))
        btns = tk.Frame(self, bg=COL["bg"])
        btns.grid(row=7, column=0, columnspan=2, sticky="e", padx=18, pady=16)
        ttk.Button(btns, text="NEW TEST", command=self._new).grid(row=0, column=0, padx=4)
        ttk.Button(btns, text="OPEN…", command=self._open).grid(row=0, column=1, padx=4)
        ttk.Button(btns, text="DONE", style="Accent.TButton", command=self.destroy).grid(row=0, column=2, padx=4)
        self._load()

    def _load(self) -> None:
        info = self.app.test.info
        for key, b in self.fields.items():
            v = getattr(info, key)
            b.configure(text=v or "tap to enter", fg=COL["text"] if v else COL["muted"])
        t = self.app.test
        where = (f"Saved in {t.folder}" if t.folder else
                 f"Saved under {t.root} once the first point is recorded")
        self.lbl_where.configure(text=f"{where}\nRuns in this test: {len(t.runs)}")

    def _edit(self, key: str, label: str) -> None:
        def done(v: str) -> None:
            setattr(self.app.test.info, key, v)
            self.app.test_changed()
            if self.winfo_exists():
                self._load()
        TextDialog(self, label, getattr(self.app.test.info, key), done, self.app.f)

    def _new(self) -> None:
        if self.app.test.runs and not messagebox.askyesno(
                "New test", "Start a new test? The current one is already saved.", parent=self):
            return
        self.app.new_test()
        self._load()

    def _open(self) -> None:
        self.destroy()
        OpenDialog(self.app)


class OpenDialog(tk.Toplevel):
    """Reopen a saved test, to add runs to it or compare against its baseline."""

    def __init__(self, app: FlowBenchApp):
        super().__init__(app.root, bg=COL["bg"])
        self.app = app
        f = app.f
        self.title("Open a test")
        self.transient(app.root)
        tk.Label(self, text="OPEN A SAVED TEST", bg=COL["bg"], fg=COL["accent"], font=f["title"]).grid(
            row=0, column=0, sticky="w", padx=18, pady=(16, 8))
        self.tests = list_tests(app.cfg["recording"]["output_dir"])
        self.lst = tk.Listbox(self, bg=COL["panel"], fg=COL["text"], font=f["body"], width=64, height=12,
                              borderwidth=0, highlightthickness=0, selectbackground=COL["line"],
                              selectforeground=COL["text"], activestyle="none")
        self.lst.grid(row=1, column=0, sticky="nsew", padx=18)
        for _folder, created, info, n in self.tests:
            when = created[:16].replace("T", " ")
            self.lst.insert("end", f"{when}   {info.title()}   ·   {n} run{'s' if n != 1 else ''}")
        if not self.tests:
            self.lst.insert("end", "No saved tests yet")
        btns = tk.Frame(self, bg=COL["bg"])
        btns.grid(row=2, column=0, sticky="e", padx=18, pady=16)
        ttk.Button(btns, text="CANCEL", command=self.destroy).grid(row=0, column=0, padx=4)
        ttk.Button(btns, text="OPEN", style="Accent.TButton", command=self._open).grid(row=0, column=1, padx=4)
        self.lst.bind("<Double-Button-1>", lambda _e: self._open())

    def _open(self) -> None:
        sel = self.lst.curselection()
        if not sel or not self.tests:
            return
        folder = self.tests[sel[0]][0]
        self.destroy()
        self.app.open_test(folder)


class NewRunDialog(tk.Toplevel):
    """One tap starts a run: repeat the last setup, pick a common name, or type one."""

    def __init__(self, app: FlowBenchApp):
        super().__init__(app.root, bg=COL["bg"])
        self.app = app
        f = app.f
        self.title("New run")
        self.transient(app.root)
        tk.Label(self, text="NEW RUN", bg=COL["bg"], fg=COL["accent"], font=f["title"]).grid(
            row=0, column=0, columnspan=4, sticky="w", padx=18, pady=(16, 8))
        self.mode = tk.StringVar(value=app.mode.get())
        Segmented(self, [("lift", "VALVE LIFT"), ("pressure", "PRESSURE DROP")], self.mode).grid(
            row=1, column=0, columnspan=4, sticky="w", padx=18, pady=(0, 12))

        row = 2
        last = next((r for r in reversed(app.test.runs) if r.points), None)
        if last:
            n = len(app.test.group_runs(last)) + 1
            ttk.Button(self, text=f"REPEAT  {last.name}  (run {n})", style="Accent.TButton",
                       command=lambda: self._start(last.name, last.mode)).grid(
                row=row, column=0, columnspan=4, sticky="ew", padx=18, pady=(0, 12))
            row += 1
        names = list(app.cfg.get("run_names", ["Baseline", "Stock", "Port 1", "Port 2", "Port 3", "Final"]))
        for i, name in enumerate(names):
            ttk.Button(self, text=name, command=lambda nm=name: self._start(nm)).grid(
                row=row + i // 4, column=i % 4, sticky="ew", padx=(18 if i % 4 == 0 else 4, 4), pady=4)
        row += (len(names) + 3) // 4
        btns = tk.Frame(self, bg=COL["bg"])
        btns.grid(row=row, column=0, columnspan=4, sticky="e", padx=18, pady=16)
        ttk.Button(btns, text="TYPE A NAME…", command=self._type).grid(row=0, column=0, padx=4)
        ttk.Button(btns, text="CANCEL", command=self.destroy).grid(row=0, column=1, padx=4)

    def _start(self, name: str, mode: Optional[str] = None) -> None:
        self.destroy()
        self.app.start_run(name, mode or self.mode.get())

    def _type(self) -> None:
        mode = self.mode.get()
        self.destroy()
        TextDialog(self.app.root, "Run name", "", lambda nm: nm and self.app.start_run(nm, mode), self.app.f)


class CalibrationDialog(tk.Toplevel):
    """Run each plug in turn; the results list shows the correction each one implies."""

    def __init__(self, app: FlowBenchApp):
        super().__init__(app.root, bg=COL["bg"])
        self.app = app
        f = app.f
        self.title("Calibrate with plugs")
        self.transient(app.root)
        self.plug = tk.StringVar(value="0")
        self.plugs = app.cfg["plugs"]

        tk.Label(self, text="CALIBRATE WITH PLUGS", bg=COL["bg"], fg=COL["accent"], font=f["title"]).grid(
            row=0, column=0, columnspan=2, sticky="w", padx=18, pady=(16, 2))
        s = app.settings
        now = f"MAF × {s.maf_factor:.3f}" + (f", venturi C = {s.venturi_c:.4f}" if app.has_venturi else "")
        tk.Label(self, text="Fit a plug, run the vac, press START. Repeat for each plug, then APPLY.\n"
                            f"Flow is measured by the {SOURCE_NAME[app.source]}. Now: {now}",
                 bg=COL["bg"], fg=COL["muted"], font=f["small"], justify="left").grid(
            row=1, column=0, columnspan=2, sticky="w", padx=18, pady=(0, 10))

        Segmented(self, [(str(i), f"{p['name']}  ·  {p['diameter_in']:.3f}\"")
                         for i, p in enumerate(self.plugs)], self.plug, vertical=True).grid(
            row=2, column=0, sticky="nw", padx=18)

        self.results = tk.Listbox(self, bg=COL["panel"], fg=COL["text"], font=f["small"], width=56,
                                  height=8, borderwidth=0, highlightthickness=0)
        self.results.grid(row=2, column=1, sticky="nsew", padx=(10, 18))

        btns = tk.Frame(self, bg=COL["bg"])
        btns.grid(row=3, column=0, columnspan=2, sticky="e", padx=18, pady=16)
        self.btn_start = ttk.Button(btns, text="START", style="Accent.TButton", command=self._start)
        self.btn_apply = ttk.Button(btns, text="APPLY", command=self._apply)
        self.btn_close = ttk.Button(btns, text="CLOSE", command=self.destroy)
        for i, b in enumerate((self.btn_start, self.btn_apply, self.btn_close)):
            b.grid(row=0, column=i, padx=4)
        self.btn_apply.state(["disabled"])

    def _start(self) -> None:
        self.app.run_plug(self.plugs[int(self.plug.get())])

    def busy(self, busy: bool) -> None:
        for b in (self.btn_start, self.btn_close):
            b.state(["disabled"] if busy else ["!disabled"])

    def show_result(self, r: dict) -> None:
        bits = ([f"MAF ×{r['maf_factor']:.3f}"] if r["maf_factor"] else []) + \
               ([f"C {r['c']:.4f}"] if r["c"] else [])
        self.results.insert("end", f"{r['plug']}: ref {r['ref_cfm']:.1f} / read {_fmt(r['measured_cfm'])} CFM"
                                   f"  →  {' · '.join(bits)}")
        self.btn_apply.state(["!disabled"])

    def _apply(self) -> None:
        note = self.app.apply_calibration()
        self.results.insert("end", "")
        self.results.insert("end", note)
        self.btn_apply.state(["disabled"])


class SystemDialog(tk.Toplevel):
    """Versions, data sharing and updates through GitHub (hub.py has the details)."""

    ROWS = (("app", "App"), ("fw", "Firmware"), ("github", "GitHub"), ("data", "Data"))

    def __init__(self, app: FlowBenchApp):
        super().__init__(app.root, bg=COL["bg"])
        self.app = app
        f = app.f
        self.title("System")
        self.transient(app.root)
        self.protocol("WM_DELETE_WINDOW", self._close)
        self.columnconfigure(1, weight=1)
        self.installed = False
        tk.Label(self, text="SYSTEM", bg=COL["bg"], fg=COL["accent"], font=f["title"]).grid(
            row=0, column=0, columnspan=2, sticky="w", padx=18, pady=(16, 10))
        self.rows = {}
        for i, (key, label) in enumerate(self.ROWS):
            tk.Label(self, text=label.upper(), bg=COL["bg"], fg=COL["muted"], font=f["tile_lbl"]).grid(
                row=1 + i, column=0, sticky="nw", padx=(18, 12), pady=8)
            lab = tk.Label(self, text="", bg=COL["panel"], fg=COL["text"], font=f["body"], anchor="w",
                           justify="left", wraplength=680, width=56, padx=14, pady=10)
            lab.grid(row=1 + i, column=1, sticky="ew", padx=(0, 18), pady=4)
            self.rows[key] = lab
        self.lbl_msg = tk.Label(self, text="", bg=COL["bg"], fg=COL["muted"], font=f["small"],
                                justify="left", anchor="w", wraplength=800)
        self.lbl_msg.grid(row=5, column=0, columnspan=2, sticky="ew", padx=18, pady=(8, 0))
        btns = tk.Frame(self, bg=COL["bg"])
        btns.grid(row=6, column=0, columnspan=2, sticky="e", padx=18, pady=16)
        self.b_sync = ttk.Button(btns, text="UPLOAD DATA", command=self._sync)
        self.b_check = ttk.Button(btns, text="CHECK FOR UPDATES", command=self._check)
        self.b_install = ttk.Button(btns, text="INSTALL APP UPDATE", command=self._install)
        self.b_flash = ttk.Button(btns, text="FLASH FIRMWARE", command=self._flash)
        self.b_restart = ttk.Button(btns, text="RESTART APP", command=self._restart)
        self.b_close = ttk.Button(btns, text="CLOSE", style="Accent.TButton", command=self._close)
        for i, b in enumerate((self.b_sync, self.b_check, self.b_install)):
            b.grid(row=0, column=i, padx=4, pady=4, sticky="ew")
        for i, b in enumerate((self.b_flash, self.b_restart, self.b_close)):
            b.grid(row=1, column=i, padx=4, pady=4, sticky="ew")
        self.refresh()
        if app.hub and app.update_info is None and not app.hub_busy:
            app.check_updates(quiet=True)

    def refresh(self) -> None:
        if not self.winfo_exists():
            return
        a, hub, info = self.app, self.app.hub, self.app.update_info
        board = a.inventory.get("fw") if a.link_up and not a.simulated else None

        app_txt = f"{__version__} running"
        if info and info.get("app_remote"):
            app_txt += f"  ·  {info['app_remote']} on GitHub" + ("  —  newer" if info["app_newer"] else "  (current)")
        if self.installed:
            app_txt += "\nUpdate installed: RESTART APP to use it"
        fw_txt = f"{board} on the board ({a.inventory.get('board', 'ESP32-S3')})" if board else "board not connected"
        if info and info.get("fw_remote"):
            fw_txt += f"  ·  {info['fw_remote']} on GitHub" + ("  —  newer" if board and is_newer(info["fw_remote"], board) else "")
        if hub:
            gh = (f"github.com/{hub.conf['repo']}  ·  this bench uploads as {hub.bench}\n"
                  + ("Token found" if hub.has_token else
                     f"No token: uploads are off. Put a GitHub token in {hub.conf['token_file']}"))
            if a.simulated:
                data = "Simulator: test data isn't uploaded"
            else:
                pend = len(hub.data.pending())
                data = (f"{pend} test{'s' if pend != 1 else ''} waiting to upload  ·  last upload "
                        f"{hub.data.state.get('last_sync', 'never')}")
                if hub.data.state.get("last_error"):
                    data += f"\nLast problem: {hub.data.state['last_error']}"
        else:
            gh = data = "Not set up"
        for key, text in (("app", app_txt), ("fw", fw_txt), ("github", gh), ("data", data)):
            self.rows[key].configure(text=text)
        if a.hub_busy:
            self.lbl_msg.configure(text="Working with GitHub…", fg=COL["warn"])

        def enable(b, ok: bool) -> None:
            b.state(["!disabled"] if ok and not a.hub_busy else ["disabled"])
        enable(self.b_sync, bool(hub) and not a.simulated and hub.has_token and bool(hub.data.pending()))
        enable(self.b_check, bool(hub))
        enable(self.b_install, bool(info and info["app_newer"]) and not self.installed)
        fw = info and (info["manifest"].get("firmware") or {}).get("app")
        self.b_flash.configure(text=f"FLASH FIRMWARE {info['fw_remote']}" if fw else "FLASH FIRMWARE")
        enable(self.b_flash, bool(fw) and board is not None)

    def _say(self, text: str, sev: str = "muted") -> None:
        self.lbl_msg.configure(text=text, fg=COL.get(sev, COL["muted"]))

    def _sync(self) -> None:
        self._say("Uploading…", "warn")
        self.app.sync_data()

    def _check(self) -> None:
        self._say("Checking GitHub…", "warn")
        self.app.check_updates()

    def _install(self) -> None:
        info = self.app.update_info
        if not messagebox.askyesno(
                "Install the update?",
                f"Replace app {__version__} with {info['app_remote']}?\n\nThe current files are kept in "
                "a backup folder, and config.yaml (this bench's settings) isn't touched. Restart the app "
                "afterwards for the update to take effect.", parent=self):
            return

        def then(res, err) -> None:
            if err:
                self._say(f"Not installed, nothing changed: {err}", "bad")
            else:
                self.installed = True
                self._say(f"Installed ({res['changed']} files changed). Previous files: {res['backup']}", "good")
            self.refresh()
        self._say("Downloading and checking the update…", "warn")
        self.app.install_update(then)

    def _flash(self) -> None:
        why = self.app.flash_blocked()
        if why:
            self._say(f"Can't flash now: {why}", "bad")
            return
        info = self.app.update_info
        if not messagebox.askyesno(
                "Flash the board?",
                f"Write firmware {info['fw_remote']} to the board (it has {self.app.inventory.get('fw')})?\n\n"
                "The board restarts and the motors stay off. It takes about half a minute; don't "
                "unplug the USB cable meanwhile.", parent=self):
            return

        def then(ver, err) -> None:
            self._say(f"Not flashed: {err}" if err else f"Flashed {ver}. The board is restarting.",
                      "bad" if err else "good")
            self.refresh()
        self._say("Downloading the firmware, then flashing…", "warn")
        self.app.flash_firmware(then)

    def _restart(self) -> None:
        msg = "Restart the flow bench app now?" + ("\n\nThe motors will be switched off." if self.app.relays.any_on() else "")
        if messagebox.askokcancel("Restart", msg, parent=self):
            self.app.restart_app()

    def _close(self) -> None:
        self.app.system_dialog = None
        self.destroy()
