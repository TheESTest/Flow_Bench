"""Tests, runs and points: what was recorded, how runs compare, and where it all lives on disk.

A *test* is one part on the bench: customer, part name, part number and notes. It holds
*runs*, one sweep each, named by the operator ("Stock", "Port 1"). Runs that share a name and
mode are repeats of the same setup: their spread is the bench's repeatability, and comparisons
against the baseline use their average.

Two kinds of run:
  lift      x = valve lift; flow corrected to the reference test pressure (28")
  pressure  x = test pressure (pressure-drop testing); flow at the measured test pressure

Points match across runs by key: the lift ("0.300") or the target test pressure ("10").

On disk, each test is a folder under the output directory, rewritten after every point:
  2026-10-02_1430 Pro Xe Automotive - Turbo manifold/
      test.json            everything, for reopening the test later
      run01 Stock.csv      one CSV per run, for Excel
"""

from __future__ import annotations

import csv
import json
import math
import os
import re
import statistics
from collections import OrderedDict
from dataclasses import asdict, dataclass, field, fields
from datetime import datetime
from pathlib import Path
from typing import Optional

MODES = ("lift", "pressure")
MODE_LABEL = {"lift": "valve lift", "pressure": "pressure drop"}


# ================================================================ records
@dataclass
class TestInfo:
    __test__ = False          # not a pytest test class, despite the name

    customer: str = ""
    part_name: str = ""
    part_number: str = ""
    notes: str = ""

    def title(self) -> str:
        bits = [b for b in (self.customer, self.part_name, self.part_number) if b]
        return " · ".join(bits) or "Untitled test"


@dataclass
class Point:
    key: str                  # matches the same test point across runs
    label: str                # how the point is shown: 0.300 or 10"
    x: float                  # plotted x: lift, or measured test pressure (inH2O)
    direction: str
    acfm: float               # primary flow at the measured test pressure, in today's air
    cfm_ref: float            # the same, corrected to the reference test pressure
    density_k: float          # multiply by this for standard air (physics.density_correction)
    test_inh2o: float
    target_inh2o: Optional[float] = None
    other_acfm: Optional[float] = None       # the cross-check source (venturi if MAF is primary)
    other_cfm_ref: Optional[float] = None
    pitot_fps: Optional[float] = None
    baro_pa: Optional[float] = None
    t_amb_c: Optional[float] = None
    rh_pct: Optional[float] = None
    t_stream_c: Optional[float] = None
    stability_pct: Optional[float] = None
    timestamp: str = ""
    extra: dict = field(default_factory=dict)   # everything else, for the CSV

    def cfm(self, mode: str, std_air: bool) -> float:
        """The headline number: at 28" for a lift run, at the measured pressure for a
        pressure-drop run; optionally expressed in standard air."""
        v = self.cfm_ref if mode == "lift" else self.acfm
        if v is None:
            return float("nan")
        return v * (self.density_k or 1.0) if std_air else v

    def other_cfm(self, mode: str, std_air: bool) -> Optional[float]:
        v = self.other_cfm_ref if mode == "lift" else self.other_acfm
        if v is None or not math.isfinite(v):
            return None
        return v * self.density_k if std_air else v

    @classmethod
    def from_dict(cls, d: dict) -> "Point":
        names = {f.name for f in fields(cls)}
        known = {k: v for k, v in d.items() if k in names}
        known.setdefault("extra", {}).update({k: v for k, v in d.items() if k not in names})
        return cls(**known)


def lift_key(lift: float) -> tuple[str, str]:
    return f"{lift:.3f}", f"{lift:.3f}"


def pressure_key(target_inh2o: float) -> tuple[str, str]:
    return f"{target_inh2o:g}", f'{target_inh2o:g}"'


@dataclass
class Run:
    id: int
    name: str
    mode: str
    created: str = ""
    shown: bool = True        # hidden runs are left out of the graph and every statistic
    points: list = field(default_factory=list)

    def upsert(self, p: Point) -> bool:
        """Add a point, replacing an earlier one at the same test point. True if replaced."""
        for i, q in enumerate(self.points):
            if q.direction == p.direction and q.key == p.key:
                self.points[i] = p
                return True
        self.points.append(p)
        return False

    def sorted_points(self) -> list:
        return sorted(self.points, key=lambda p: (p.direction != "Intake", _num(p.key), p.x))


# ================================================================ statistics
@dataclass(frozen=True)
class Stats:
    n: int
    mean: float
    lo: float
    hi: float
    sd: float                 # sample standard deviation; NaN for a single run

    @property
    def cv_pct(self) -> float:
        return 100.0 * self.sd / self.mean if self.n > 1 and self.mean else float("nan")


def stats(values) -> Optional[Stats]:
    vals = [v for v in values if v is not None and math.isfinite(v)]
    if not vals:
        return None
    sd = statistics.stdev(vals) if len(vals) > 1 else float("nan")
    return Stats(len(vals), statistics.fmean(vals), min(vals), max(vals), sd)


# Two-sided 95 % critical values of Student's t, by degrees of freedom.
_T95 = ((1, 12.706), (2, 4.303), (3, 3.182), (4, 2.776), (5, 2.571), (6, 2.447), (7, 2.365),
        (8, 2.306), (9, 2.262), (10, 2.228), (12, 2.179), (15, 2.131), (20, 2.086),
        (30, 2.042), (60, 2.000), (10 ** 9, 1.960))


def t95(df: float) -> float:
    """Critical t for (possibly fractional) degrees of freedom: interpolated in 1/df between
    tabulated values, the usual way. Below df 1 it holds at the df-1 value."""
    if df <= _T95[0][0]:
        return _T95[0][1]
    for (d0, t0), (d1, t1) in zip(_T95, _T95[1:]):
        if df <= d1:
            f = (1 / df - 1 / d0) / (1 / d1 - 1 / d0)
            return t0 + f * (t1 - t0)
    return _T95[-1][1]


def significant(base: Stats, mod: Stats) -> Optional[bool]:
    """Is the difference between two sets of repeats bigger than their run-to-run scatter?
    Welch's t-test at 95 %. None when either side has a single run: one run can't show its
    own variation, so there's nothing to judge the difference against."""
    if base.n < 2 or mod.n < 2:
        return None
    va, vb = base.sd ** 2 / base.n, mod.sd ** 2 / mod.n
    se = math.sqrt(va + vb)
    diff = mod.mean - base.mean
    if se == 0.0:
        return diff != 0.0
    denom = (va ** 2 / (base.n - 1) if va else 0.0) + (vb ** 2 / (mod.n - 1) if vb else 0.0)
    df = (va + vb) ** 2 / denom
    return abs(diff) > t95(df) * se


# ================================================================ the test
class FlowTest:
    def __init__(self, root_dir, info: Optional[TestInfo] = None, created: Optional[str] = None,
                 folder: Optional[Path] = None):
        self.root = Path(root_dir).expanduser()
        self.info = info or TestInfo()
        self.created = created or datetime.now().isoformat(timespec="seconds")
        self.folder = folder            # created on the first save
        self.runs: list = []
        self.baseline: Optional[str] = None
        self.current: Optional[Run] = None

    # ------------------------------------------------------------ runs
    def default_name(self) -> str:
        names = {r.name for r in self.runs}
        n = len(self.runs) + 1
        while f"Run {n}" in names:
            n += 1
        return f"Run {n}"

    def new_run(self, name: str, mode: str) -> Run:
        if self.current is not None and not self.current.points and self.current in self.runs:
            self.runs.remove(self.current)     # started but never recorded: don't keep it
        run = Run(id=max((r.id for r in self.runs), default=0) + 1, name=name.strip() or self.default_name(),
                  mode=mode if mode in MODES else "lift", created=datetime.now().isoformat(timespec="seconds"))
        self.runs.append(run)
        self.current = run
        return run

    def delete_run(self, run: Run) -> None:
        self.runs.remove(run)
        if self.current is run:
            self.current = None
        if self.baseline and not any(r.name == self.baseline for r in self.runs):
            self.baseline = None

    def rename_run(self, run: Run, name: str) -> None:
        old, run.name = run.name, name.strip() or run.name
        if self.baseline == old and not any(r.name == old for r in self.runs):
            self.baseline = run.name

    def group_runs(self, run: Run) -> list:
        return [r for r in self.runs if r.name == run.name and r.mode == run.mode]

    def repeat_no(self, run: Run) -> int:
        return self.group_runs(run).index(run) + 1

    def run_title(self, run: Run) -> str:
        return f"{run.name} #{self.repeat_no(run)}" if len(self.group_runs(run)) > 1 else run.name

    def color_slot(self, name: str) -> int:
        """Stable colour index per run name: order of first appearance in the test. Hiding or
        deleting a run never repaints the others."""
        order = list(OrderedDict.fromkeys(r.name for r in self.runs))
        return order.index(name) if name in order else len(order)

    def groups(self, mode: str) -> "OrderedDict[str, list]":
        """Shown runs of one mode, grouped by name, in the order each name first appeared in
        the test (so hiding a run never reorders the groups or moves the default baseline)."""
        acc: dict = {}
        for r in self.runs:
            if r.mode == mode and r.shown and r.points:
                acc.setdefault(r.name, []).append(r)
        return OrderedDict(sorted(acc.items(), key=lambda kv: self.color_slot(kv[0])))

    def baseline_name(self, mode: str) -> Optional[str]:
        g = self.groups(mode)
        if self.baseline in g:
            return self.baseline
        return next(iter(g), None)

    # ------------------------------------------------------------ statistics
    def group_points(self, runs: list, mode: str, std_air: bool) -> "OrderedDict":
        """Per test point across a group's runs: {(direction, key): {label, x, stats}}."""
        acc: dict = {}
        for r in runs:
            for p in r.points:
                a = acc.setdefault((p.direction, p.key), {"label": p.label, "xs": [], "ys": []})
                a["xs"].append(p.x)
                a["ys"].append(p.cfm(mode, std_air))
        out: OrderedDict = OrderedDict()
        for k in sorted(acc, key=lambda k: (k[0] != "Intake", _num(k[1]))):
            s = stats(acc[k]["ys"])
            if s:
                out[k] = {"label": acc[k]["label"], "x": statistics.fmean(acc[k]["xs"]), "stats": s}
        return out

    def compare(self, mode: str, std_air: bool) -> tuple:
        """Every shown group against the baseline group, point by point.
        Returns (baseline name, baseline run count, [{name, runs, rows, mean_pct}])."""
        groups = self.groups(mode)
        base_name = self.baseline_name(mode)
        if base_name is None:
            return None, 0, []
        base = self.group_points(groups[base_name], mode, std_air)
        out = []
        for name, runs in groups.items():
            if name == base_name:
                continue
            mod = self.group_points(runs, mode, std_air)
            rows = []
            for k, m in mod.items():
                b = base.get(k)
                if not b or not b["stats"].mean:
                    continue
                bs, ms = b["stats"], m["stats"]
                delta = ms.mean - bs.mean
                rows.append({"direction": k[0], "key": k[1], "label": m["label"], "base": bs, "mod": ms,
                             "delta": delta, "pct": 100.0 * delta / bs.mean, "real": significant(bs, ms)})
            pcts = [r["pct"] for r in rows]
            out.append({"name": name, "runs": len(runs), "rows": rows,
                        "mean_pct": statistics.fmean(pcts) if pcts else None})
        return base_name, len(groups[base_name]), out

    # ------------------------------------------------------------ disk
    def _wanted_folder(self) -> Path:
        stamp = datetime.fromisoformat(self.created).strftime("%Y-%m-%d_%H%M")
        who = " - ".join(b for b in (self.info.customer, self.info.part_name) if b) or "Untitled test"
        return self.root / f"{stamp} {_safe(who)}"

    def save(self, only: Optional[Run] = None) -> Path:
        """Write test.json and one CSV per run. With `only`, just that run's CSV: what a new
        point needs. Renaming or deleting a run, or editing the test details, needs the full save
        (other runs' file names, repeat numbers and header columns change)."""
        wanted = self._wanted_folder()
        if self.folder is None:
            self.folder = wanted
        elif self.folder != wanted and self.folder.exists() and not wanted.exists():
            try:
                self.folder.rename(wanted)     # follow the customer/part name if it changed
                self.folder = wanted
            except OSError:
                pass
        self.folder.mkdir(parents=True, exist_ok=True)

        doc = {"version": 1, "created": self.created, "info": asdict(self.info), "baseline": self.baseline,
               "runs": [{"id": r.id, "name": r.name, "mode": r.mode, "created": r.created, "shown": r.shown,
                         "points": [asdict(p) for p in r.points]} for r in self.runs]}
        _atomic_write(self.folder / "test.json", json.dumps(_clean(doc), indent=1, allow_nan=False))

        if only is not None and only in self.runs:
            self._write_csv(self.folder / f"run{only.id:02d} {_safe(only.name)}.csv", only)
            return self.folder
        keep = set()
        for r in self.runs:
            name = f"run{r.id:02d} {_safe(r.name)}.csv"
            keep.add(name)
            self._write_csv(self.folder / name, r)
        for f in self.folder.glob("run[0-9][0-9]*.csv"):
            if f.name not in keep:      # a run that was renamed or deleted
                f.unlink(missing_ok=True)
        return self.folder

    def _write_csv(self, path: Path, run: Run) -> None:
        extra_cols = sorted({k for p in run.points for k in p.extra})
        cols = CSV_COLUMNS + tuple(c for c in extra_cols if c not in CSV_COLUMNS)
        rows = []
        for p in run.sorted_points():
            row = asdict(p)
            row.update(p.extra)
            row.update({"customer": self.info.customer, "part_name": self.info.part_name,
                        "part_number": self.info.part_number, "notes": self.info.notes,
                        "run": run.name, "repeat": self.repeat_no(run), "mode": run.mode,
                        "point": p.label, "x_units": "in" if run.mode == "lift" else "inH2O",
                        "cfm": p.cfm(run.mode, False), "cfm_std_air": p.cfm(run.mode, True)})
            rows.append([_fmt(row.get(c)) for c in cols])
        tmp = path.with_suffix(".tmp")
        with tmp.open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(cols)
            w.writerows(rows)
        os.replace(tmp, path)

    @classmethod
    def load(cls, folder) -> "FlowTest":
        folder = Path(folder)
        doc = json.loads((folder / "test.json").read_text(encoding="utf-8"))
        t = cls(folder.parent, _info(doc.get("info")), doc.get("created"), folder)
        t.baseline = doc.get("baseline")
        for rd in doc.get("runs", []):
            run = Run(id=rd["id"], name=rd["name"], mode=rd.get("mode", "lift"),
                      created=rd.get("created", ""), shown=rd.get("shown", True))
            run.points = [Point.from_dict(p) for p in rd.get("points", [])]
            t.runs.append(run)
        return t


def list_tests(root) -> list:
    """Saved tests under the output directory, newest first: [(folder, created, info, runs)]."""
    out = []
    root = Path(root).expanduser()
    if not root.exists():
        return out
    for f in root.glob("*/test.json"):
        try:
            doc = json.loads(f.read_text(encoding="utf-8"))
            out.append((f.parent, doc.get("created", ""), _info(doc.get("info")),
                        len(doc.get("runs", []))))
        except (OSError, ValueError, TypeError):
            continue      # a damaged test must not hide the others
    return sorted(out, key=lambda t: t[1], reverse=True)


CSV_COLUMNS = (
    "timestamp", "customer", "part_name", "part_number", "run", "repeat", "mode", "point",
    "direction", "x", "x_units", "target_inh2o", "cfm", "cfm_std_air", "acfm", "cfm_ref",
    "test_inh2o", "stability_pct", "other_acfm", "other_cfm_ref", "pitot_fps",
    "baro_pa", "t_amb_c", "rh_pct", "t_stream_c", "density_k", "notes",
)


# ================================================================ helpers
def _num(s: str) -> float:
    try:
        return float(s)
    except (TypeError, ValueError):
        return float("inf")


def _safe(name: str) -> str:
    """A name that's safe as a file or folder name on Linux and Windows."""
    s = re.sub(r'[<>:"/\\|?*\x00-\x1f]', "_", name).strip(" .")
    return s[:80] or "untitled"


def _fmt(v):
    if v is None:
        return ""
    if isinstance(v, float):
        return "" if not math.isfinite(v) else f"{v:.5g}"
    return v


def _clean(o):
    """NaN and infinity aren't valid JSON for other tools: store them as null."""
    if isinstance(o, float) and not math.isfinite(o):
        return None
    if isinstance(o, dict):
        return {k: _clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_clean(v) for v in o]
    return o


def _atomic_write(path: Path, text: str) -> None:
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def _info(d: dict) -> TestInfo:
    names = {f.name for f in fields(TestInfo)}
    return TestInfo(**{k: str(v or "") for k, v in (d or {}).items() if k in names})
