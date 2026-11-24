"""Turning a capture window into a recorded point. (Saving lives in session.py.)"""

from __future__ import annotations

import math
import statistics
from datetime import datetime
from typing import Iterable, Optional

from . import physics as ph
from .session import Point, lift_key, pressure_key

SOURCE_NAME = {"maf": "MAF", "venturi": "venturi"}

AVERAGED_KEYS = ("hsc0", "hsc1", "sdp", "maf_v", "v5", "iat_v", "v33", "baro", "t_amb", "rh",
                 "t_brd", "t_str", "ct1", "ct2", "ct3", "ct4", "v12")

# What each reading can physically be. Anything outside is a read garbled on its way (an I2C
# transfer upset by another master on the bus, say), not air: it counts as missing, because one
# such value would wreck an average, and worse, the flow maths behind it.
PLAUSIBLE = {
    "hsc0": (-60000.0, 60000.0), "hsc1": (-60000.0, 60000.0),   # Pa: ±40 kPa parts, with margin
    "sdp": (-700.0, 700.0),                                     # Pa: the SDP810-500Pa saturates first
    "maf_v": (-0.5, 6.0), "v5": (0.0, 6.0), "iat_v": (-0.1, 3.6), "v33": (0.0, 3.6),
    "baro": (30000.0, 115000.0),       # Pa: beyond a BME280's 300-1100 hPa
    "t_amb": (-40.0, 85.0), "t_brd": (-40.0, 125.0), "t_str": (-55.0, 125.0), "rh": (0.0, 100.0),
    "ct1": (-1.0, 100.0), "ct2": (-1.0, 100.0), "ct3": (-1.0, 100.0), "ct4": (-1.0, 100.0),
    "v12": (-1.0, 40.0),
}


def _finite(values: Iterable) -> list:
    return [v for v in values if isinstance(v, (int, float)) and math.isfinite(v)]


def plausible(key: str, v) -> bool:
    lo, hi = PLAUSIBLE.get(key, (-math.inf, math.inf))
    return isinstance(v, (int, float)) and math.isfinite(v) and lo <= v <= hi


def average(samples: list) -> dict:
    """Mean of each field across the window. A field that never arrived, or arrived only as
    nonsense, stays None."""
    out = {"n": len(samples)}
    for key in AVERAGED_KEYS:
        vals = [v for v in (s.get(key) for s in samples) if plausible(key, v)]
        out[key] = statistics.fmean(vals) if vals else None
    flags = 0
    for s in samples:
        flags |= int(s.get("flags") or 0)
    out["flags"] = flags
    return out


def stability_pct(samples: list, source: str) -> Optional[float]:
    """Standard deviation of one raw channel as % of its mean — a 'hold steady' indicator."""
    vals = _finite(s.get(source) for s in samples)
    if len(vals) < 3:
        return None
    mean = statistics.fmean(vals)
    if abs(mean) < 1e-9:
        return None
    return 100.0 * statistics.pstdev(vals) / abs(mean)


def make_point(settings, samples: list, xval: float, direction: str, mode: str):
    """Average a capture into a Point. Returns (point, result, error): point is None and
    error says why when the capture can't be recorded.

    xval is the valve lift for a lift run, or the target test pressure for a pressure-drop
    run (whose plotted x is then the pressure actually measured)."""
    if len(samples) < 10:
        return None, None, f"Only {len(samples)} samples arrived — is the ESP32 streaming?"
    avg = average(samples)
    inp = settings.inputs(avg)
    r = ph.compute(inp, settings.params())
    source = r.flow_source
    if r.below_min_test:
        return None, r, "Test pressure too low to record — is the vac running?"
    if not math.isfinite(r.flow_acfm) or r.flow_acfm <= 0:
        return None, r, f"No {SOURCE_NAME[source]} flow reading — check its wiring"

    lift = mode == "lift"
    key, label = lift_key(xval) if lift else pressure_key(xval)
    # The cross-check source, but only while its sensor is answering.
    if source == "maf":
        venturi_ok = settings.has_venturi and not avg["flags"] & (1 << 1) and r.mass_kg_s > 0
        other = (r.acfm, r.cfm_ref) if venturi_ok else (None, None)
    else:
        other = (r.maf_acfm, r.maf_cfm_ref) if not avg["flags"] & (1 << 3) else (None, None)
    p = Point(
        key=key, label=label, x=xval if lift else r.test_inh2o, direction=direction,
        acfm=r.flow_acfm, cfm_ref=r.flow_cfm_ref, density_k=r.density_k, test_inh2o=r.test_inh2o,
        target_inh2o=None if lift else xval, other_acfm=other[0], other_cfm_ref=other[1],
        pitot_fps=r.pitot_fps, baro_pa=inp.baro_pa, t_amb_c=inp.t_amb_c, rh_pct=inp.rh_pct,
        t_stream_c=inp.t_stream_c,
        stability_pct=stability_pct(samples, settings.cfg["channels"]["test_pressure"]["source"]),
        timestamp=datetime.now().isoformat(timespec="seconds"),
        extra={"flow_source": source, "venturi_dp_pa": inp.venturi_dp_pa,
               "pitot_q_pa": inp.pitot_q_pa, "maf_v": inp.maf_v, "v5": inp.v5,
               "rho_amb": r.rho_amb, "rho_std": r.rho_std, "scfm_ref_diyfb": r.scfm_ref,
               **{f"motor{ch}_a": avg.get(f"ct{ch}") for ch in range(1, 5)},
               "supply_12v": avg.get("v12"), "t_board_c": avg.get("t_brd"),
               "venturi_c": settings.venturi_c, "maf_factor": settings.maf_factor,
               "samples": len(samples), "flags": avg["flags"]},
    )
    return p, r, None
