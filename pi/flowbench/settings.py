"""Configuration (human-edited ``config.yaml``) and state (machine-written ``state.json``).

The split keeps comments in config.yaml intact: calibration and zeroing never rewrite it.
Anything in state.json overrides the matching config value.
"""

from __future__ import annotations

import json
import math
from datetime import datetime
from pathlib import Path
from typing import Optional

import yaml

from . import physics as ph

SOURCES = ("hsc0", "hsc1", "sdp")


class Settings:
    def __init__(self, config_path: Path, state_name: str = "state.json"):
        """state_name: the simulator uses its own file, so fake data never rezeroes or
        recalibrates the real bench."""
        self.config_path = Path(config_path)
        self.cfg = yaml.safe_load(self.config_path.read_text(encoding="utf-8"))
        self.state_path = self.config_path.with_name(state_name)
        self.state = self._load_state()

    # ------------------------------------------------------------ state
    def _load_state(self) -> dict:
        state = {"zero": {s: 0.0 for s in SOURCES}, "venturi_c": None, "maf_factor": None,
                 "calibrated_at": None, "zeroed_at": None}
        if self.state_path.exists():
            try:
                state.update(json.loads(self.state_path.read_text(encoding="utf-8")))
            except (OSError, json.JSONDecodeError):
                pass   # a corrupt state file must never stop the bench starting
        return state

    def save_state(self) -> None:
        self.state_path.write_text(json.dumps(self.state, indent=2), encoding="utf-8")

    def set_zero(self, offsets: dict) -> None:
        self.state["zero"] = {s: float(offsets.get(s, 0.0)) for s in SOURCES}
        self.state["zeroed_at"] = datetime.now().isoformat(timespec="seconds")
        self.save_state()

    def set_calibration(self, venturi_c: Optional[float], maf_factor: Optional[float]) -> None:
        """Either may be None: a bench without a venturi calibrates only its MAF."""
        if venturi_c is not None:
            self.state["venturi_c"] = venturi_c
        if maf_factor is not None:
            self.state["maf_factor"] = maf_factor
        self.state["calibrated_at"] = datetime.now().isoformat(timespec="seconds")
        self.save_state()

    def set_pref(self, key: str, value) -> None:
        """Remember a display choice (std air on/off, ...) across restarts."""
        self.state.setdefault("prefs", {})[key] = value
        self.save_state()

    def pref(self, key: str, default=None):
        return self.state.get("prefs", {}).get(key, default)

    # ------------------------------------------------------------ derived
    @property
    def venturi_c(self) -> float:
        return self.state.get("venturi_c") or self.cfg["venturi"]["discharge_coefficient"]

    @property
    def maf_factor(self) -> float:
        return self.state.get("maf_factor") or self.cfg["maf"].get("correction_factor", 1.0)

    @property
    def has_pitot(self) -> bool:
        return bool(self.cfg.get("sensors", {}).get("pitot", True))

    @property
    def has_venturi(self) -> bool:
        return bool(self.cfg.get("sensors", {}).get("venturi", True))

    @property
    def flow_source(self) -> str:
        src = self.cfg.get("flow", {}).get("primary", "venturi")
        if src == "venturi" and not self.has_venturi:
            return "maf"            # no venturi fitted: the MAF is all there is
        return src if src in ("maf", "venturi") else "venturi"

    def maf_air_temp(self, raw: dict) -> Optional[float]:
        """Air temperature from the MAF's own thermistor (pin 1), degC, or None if it isn't
        wired, isn't fitted, or reads outside Bosch's table."""
        t = self.cfg["maf"].get("air_temp", {})
        if not t.get("enabled", True):
            return None
        v, v_top = raw.get("iat_v"), raw.get("v33")
        if not (_ok(v) and _ok(v_top)):
            return None
        r = ph.divider_resistance(v, v_top, float(t.get("pullup_ohm", 10000.0)))
        return ph.ntc_temperature_c(r) if r is not None else None

    def params(self) -> ph.BenchParams:
        v, ref, std, maf = self.cfg["venturi"], self.cfg["reference"], self.cfg["standard"], self.cfg["maf"]
        return ph.BenchParams(
            venturi_inlet_d_m=v["inlet_diameter_mm"] / 1000.0,
            venturi_throat_d_m=v["throat_diameter_mm"] / 1000.0,
            venturi_c=self.venturi_c,
            ref_test_pressure_pa=ref["test_pressure_inh2o"] * ph.PA_PER_INH2O,
            std_temp_c=std["temperature_c"],
            std_pressure_pa=std["pressure_pa"],
            std_rh_pct=std["rh_pct"],
            maf_coeffs=tuple(maf["coefficients"]) if maf.get("enabled") else None,
            maf_vcc_correction=maf.get("vcc_correction", True),
            maf_factor=self.maf_factor,
            min_test_pressure_pa=ref.get("min_test_pressure_inh2o", 1.0) * ph.PA_PER_INH2O,
            flow_source=self.flow_source,
        )

    def map_channels(self, raw: dict) -> dict:
        """Apply zero offsets and signs, and rename sensor sources to their bench roles."""
        out = {}
        fitted = {"test_pressure": True, "venturi_dp": self.has_venturi, "pitot": self.has_pitot}
        for role, key in (("test_pressure", "test_pa"), ("venturi_dp", "venturi_dp_pa"),
                          ("pitot", "pitot_q_pa")):
            ch = self.cfg["channels"][role]
            v = raw.get(ch["source"]) if fitted[role] else None   # a removed sensor reads nothing
            if v is None or not math.isfinite(v):
                out[key] = None
            else:
                out[key] = (v - self.state["zero"].get(ch["source"], 0.0)) * ch.get("sign", 1)
        return out

    def inputs(self, raw: dict) -> ph.Inputs:
        """Averaged raw sample -> physics Inputs, with fallbacks for missing sensors."""
        m = self.map_channels(raw)
        fb = self.cfg.get("fallback", {})
        baro = raw.get("baro")
        t_amb = raw.get("t_amb")
        # Air temperature in the stream: the DS18B20 probe if fitted, else the MAF's thermistor.
        t_str = raw.get("t_str") if _ok(raw.get("t_str")) else self.maf_air_temp(raw)
        return ph.Inputs(
            test_pa=m["test_pa"] or 0.0,
            venturi_dp_pa=m["venturi_dp_pa"] or 0.0,
            baro_pa=baro if _ok(baro) else fb.get("baro_pa", 101325.0),
            t_amb_c=t_amb if _ok(t_amb) else fb.get("t_amb_c", 20.0),
            rh_pct=raw.get("rh") if _ok(raw.get("rh")) else None,
            t_stream_c=t_str,
            pitot_q_pa=m["pitot_q_pa"],
            maf_v=raw.get("maf_v") if _ok(raw.get("maf_v")) else None,
            v5=raw.get("v5") if _ok(raw.get("v5")) else None,
        )


def _ok(x) -> bool:
    return x is not None and isinstance(x, (int, float)) and math.isfinite(x)
