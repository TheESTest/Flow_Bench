"""Flow bench physics — pure functions, no I/O.

Everything the bench reports is derived here, so this is the file to read (and test) when a
number looks wrong. SI units throughout; conversions to CFM / inH2O / ft/s happen only in
``compute()`` at the very end.

Sources
-------
- Humid air density: ideal-gas mixture of dry air and water vapour; Buck (1996) saturation
  vapour pressure.
- Venturi: ISO 5167-4 (classical venturi), including its expansibility factor.
- Orifice (calibration plugs): ISO 5167-2 expansibility, free inlet (beta -> 0).
- Test-pressure correction: Q2 = Q1 * sqrt(dp2 / dp1), the standard flow-bench convention
  (SuperFlow, Performance Trends, DIY-Flow-Bench all use it).
- MAF: DIY-Flow-Bench ``mafdata.h`` 6th-order polynomial, input in millivolts, output kg/h,
  with their 5 V supply correction.
- SCFM: DIY-Flow-Bench ``convertToSCFM`` convention (same mass flow, expressed at standard
  density).
- Pitot: v = sqrt(2q / rho), with q corrected for the SDP810's absolute-pressure dependency per
  Sensirion's "SDP Signal Compensation" application note (2024), section 3.1.
- Atmospheric correction: at a fixed test pressure, flow through a restriction goes as
  1/sqrt(density), so Q_std = Q * sqrt(rho / rho_std) takes the weather out of a comparison.
- MAF air temperature: Bosch HFM 5 datasheet resistance table for the pin-1 NTC.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence

# ---------------------------------------------------------------- constants
PA_PER_INH2O = 248.84        # inches of water at 60 degF — the flow-bench convention, and DIYFB's
M3S_TO_CFM = 2118.880003     # 1 m^3/s = 35.3147 ft^3 x 60 s
MS_TO_FPS = 3.280839895
R_DRY_AIR = 287.058          # J/(kg K)
R_WATER_VAPOUR = 461.495     # J/(kg K)
KAPPA_AIR = 1.4              # isentropic exponent
SDP_CAL_PA = 96600.0         # absolute pressure Sensirion calibrates the SDP810 at


# ---------------------------------------------------------------- air
def saturation_vapour_pressure(t_c: float) -> float:
    """Saturation vapour pressure over water, Pa (Buck 1996)."""
    return 611.21 * math.exp((18.678 - t_c / 234.5) * (t_c / (257.14 + t_c)))


def vapour_pressure(t_c: float, rh_pct: float) -> float:
    """Partial pressure of water vapour, Pa."""
    return max(0.0, min(rh_pct, 100.0)) / 100.0 * saturation_vapour_pressure(t_c)


def air_density_pv(p_pa: float, t_c: float, pv_pa: float) -> float:
    """Density of humid air given total pressure and vapour partial pressure, kg/m^3."""
    t_k = t_c + 273.15
    return (p_pa - pv_pa) / (R_DRY_AIR * t_k) + pv_pa / (R_WATER_VAPOUR * t_k)


def air_density(p_pa: float, t_c: float, rh_pct: float) -> float:
    """Density of humid air, kg/m^3. Humid air is *less* dense than dry air."""
    return air_density_pv(p_pa, t_c, vapour_pressure(t_c, rh_pct))


# ---------------------------------------------------------------- venturi (ISO 5167-4)
def venturi_expansibility(beta: float, tau: float, kappa: float = KAPPA_AIR) -> float:
    """Expansibility factor epsilon. tau = p_throat / p_inlet. -> 1 as tau -> 1."""
    if tau >= 1.0 or 1.0 - tau < 1e-9:
        return 1.0
    b4 = beta ** 4
    t2k = tau ** (2.0 / kappa)
    val = (
        (kappa * t2k / (kappa - 1.0))
        * ((1.0 - b4) / (1.0 - b4 * t2k))
        * ((1.0 - tau ** ((kappa - 1.0) / kappa)) / (1.0 - tau))
    )
    return math.sqrt(val)


def venturi_mass_flow(dp_pa: float, p_inlet_pa: float, rho_inlet: float,
                      inlet_d_m: float, throat_d_m: float, c: float) -> float:
    """Mass flow through a venturi, kg/s.

    dp_pa       inlet minus throat pressure (must be measured AT the throat)
    p_inlet_pa  absolute pressure at the inlet tap
    rho_inlet   air density at the inlet tap
    c           discharge coefficient (~0.97-0.99 machined; calibrate a printed one)
    """
    if dp_pa <= 0.0:
        return 0.0
    if not (p_inlet_pa > dp_pa and rho_inlet > 0.0):
        return float("nan")       # more ΔP than there is pressure, or no air: not a real reading
    beta = throat_d_m / inlet_d_m
    tau = (p_inlet_pa - dp_pa) / p_inlet_pa
    eps = venturi_expansibility(beta, tau)
    area = math.pi / 4.0 * throat_d_m ** 2
    return c * eps * area * math.sqrt(2.0 * dp_pa * rho_inlet) / math.sqrt(1.0 - beta ** 4)


def venturi_dp_for_mass_flow(mdot: float, p_inlet_pa: float, rho_inlet: float,
                             inlet_d_m: float, throat_d_m: float, c: float) -> float:
    """Inverse of venturi_mass_flow — used by the simulator and tests."""
    beta = throat_d_m / inlet_d_m
    area = math.pi / 4.0 * throat_d_m ** 2
    dp = 0.0
    eps = 1.0
    for _ in range(8):   # eps depends weakly on dp; converges in 2-3 passes
        dp = (mdot * math.sqrt(1.0 - beta ** 4) / (c * eps * area)) ** 2 / (2.0 * rho_inlet)
        eps = venturi_expansibility(beta, (p_inlet_pa - dp) / p_inlet_pa)
    return dp


# ---------------------------------------------------------------- orifice / calibration plug
def orifice_mass_flow(dp_pa: float, p_up_pa: float, rho_up: float,
                      diameter_m: float, cd: float, beta: float = 0.0,
                      kappa: float = KAPPA_AIR) -> float:
    """Mass flow through a sharp-edged orifice, kg/s (ISO 5167-2 expansibility).

    For a calibration plug the upstream side is the room: p_up = barometric pressure,
    rho_up = ambient density, dp = the bench's test pressure, beta ~ 0.
    """
    if dp_pa <= 0.0:
        return 0.0
    if not (p_up_pa > dp_pa and rho_up > 0.0):
        return float("nan")
    tau = (p_up_pa - dp_pa) / p_up_pa
    eps = 1.0 - (0.351 + 0.256 * beta ** 4 + 0.93 * beta ** 8) * (1.0 - tau ** (1.0 / kappa))
    area = math.pi / 4.0 * diameter_m ** 2
    return cd * eps * area * math.sqrt(2.0 * dp_pa * rho_up) / math.sqrt(1.0 - beta ** 4)


def calibrated_coefficient(c_current: float, mdot_reference: float, mdot_measured: float) -> float:
    """Discharge coefficient that makes the measured flow equal the reference.
    Flow is linear in C, so this is a straight ratio."""
    if mdot_measured <= 0.0:
        raise ValueError("measured flow must be positive to calibrate")
    return c_current * mdot_reference / mdot_measured


# ---------------------------------------------------------------- corrections
def correct_to_test_pressure(flow: float, test_pa: float, target_pa: float) -> float:
    """Flow at a different test pressure: Q2 = Q1 * sqrt(dp2 / dp1)."""
    if test_pa <= 0.0:
        return float("nan")
    return flow * math.sqrt(target_pa / test_pa)


def density_correction(rho: float, rho_std: float) -> float:
    """Multiplier that expresses a flow measured in air of density rho as the flow the same
    part would pass in standard air at the same test pressure. Q = Cd A sqrt(2 dP / rho), so
    Q_std = Q * sqrt(rho / rho_std): a dense day reads low, and this lifts it back."""
    if not (rho > 0.0 and rho_std > 0.0):
        return float("nan")
    return math.sqrt(rho / rho_std)


# ---------------------------------------------------------------- MAF air temperature (Bosch HFM 5)
# Datasheet table for the pin-1 NTC: degC -> ohms. 2.00 kOhm +/-5 % at 25 degC.
HFM5_NTC_TABLE = (
    (-40, 39260.0), (-30, 22960.0), (-20, 13850.0), (-10, 8609.0), (0, 5499.0), (10, 3604.0),
    (20, 2420.0), (30, 1662.0), (40, 1166.0), (50, 835.0), (60, 609.0), (70, 452.0),
    (80, 340.0), (90, 261.0), (100, 202.0), (110, 159.0), (120, 127.0), (130, 102.0),
)


def ntc_temperature_c(r_ohm: float, table=HFM5_NTC_TABLE) -> Optional[float]:
    """Temperature from thermistor resistance: linear in ln(R) between table points.
    None outside the table, which means an open or shorted sensor rather than real air."""
    if not r_ohm or r_ohm <= 0 or not math.isfinite(r_ohm):
        return None
    lr = math.log(r_ohm)
    for (t_hi, r_hi), (t_lo, r_lo) in zip(table, table[1:]):   # R falls as T rises
        if r_lo <= r_ohm <= r_hi:
            f = (math.log(r_hi) - lr) / (math.log(r_hi) - math.log(r_lo))
            return t_hi + f * (t_lo - t_hi)
    return None


def divider_resistance(v_mid: float, v_top: float, r_pullup: float) -> Optional[float]:
    """Resistance of the lower leg of a divider (pull-up to v_top, thermistor to ground)."""
    if v_top <= 0 or not (0.01 * v_top < v_mid < 0.99 * v_top):
        return None   # pinned to a rail: thermistor open, shorted, or not fitted
    return r_pullup * v_mid / (v_top - v_mid)


# ---------------------------------------------------------------- pitot
def pitot_velocity(q_pa: float, rho: float) -> float:
    """Velocity from dynamic pressure q = total - static, m/s. Sign follows q. NaN if the
    density isn't a real one."""
    if not (rho > 0.0 and math.isfinite(q_pa)):
        return float("nan")
    return math.copysign(math.sqrt(2.0 * abs(q_pa) / rho), q_pa)


def sdp_pressure_corrected(dp_sensor_pa: float, p_abs_pa: float) -> float:
    """The SDP810's differential pressure, corrected for the absolute pressure it sits at.

    It's a thermal sensor: it measures the tiny mass flow the pressure difference pushes through
    it, and mass flow scales with density. Calibrated at 966 mbar, it reads low below that and
    high above. On a suction bench the pitot sits ~7 kPa below atmospheric: about 6 % in q.
    """
    return dp_sensor_pa * SDP_CAL_PA / p_abs_pa


# ---------------------------------------------------------------- MAF (DIY-Flow-Bench)
def maf_kg_per_h(sensor_v: float, coeffs: Sequence[float], v5_actual: Optional[float],
                 vcc_correction: bool = True) -> float:
    """DIY-Flow-Bench MAF transfer function. Polynomial input is MILLIVOLTS, output kg/h.

    vcc_correction scales the reading by 5.0 / actual rail, exactly as DIYFB does in
    sensors.cpp — kept on by default because their coefficients were fitted that way.

    One deliberate difference: DIYFB takes fabs() of the result, which turns a small negative
    polynomial value near zero flow into a spurious positive one. We clamp to zero instead.
    """
    v = sensor_v
    if vcc_correction and v5_actual and v5_actual > 4.0:
        v = v * 5.0 / v5_actual
    mv = v * 1000.0
    flow = 0.0
    power = 1.0
    for c in coeffs:
        flow += c * power
        power *= mv
    return max(flow, 0.0)


# ---------------------------------------------------------------- the whole pipeline
@dataclass(frozen=True)
class BenchParams:
    venturi_inlet_d_m: float
    venturi_throat_d_m: float
    venturi_c: float
    ref_test_pressure_pa: float
    std_temp_c: float
    std_pressure_pa: float
    std_rh_pct: float
    maf_coeffs: Optional[tuple] = None
    maf_vcc_correction: bool = True
    maf_factor: float = 1.0
    min_test_pressure_pa: float = 250.0   # ~1 inH2O; below this, extrapolating to 28" is noise
    flow_source: str = "venturi"          # which measurement is THE flow: "venturi" or "maf"


@dataclass(frozen=True)
class Inputs:
    """One set of (averaged, zeroed, sign-corrected) readings."""
    test_pa: float                      # depression across the test piece: atmosphere - plenum
    venturi_dp_pa: float                # venturi inlet - throat
    baro_pa: float
    t_amb_c: float
    rh_pct: Optional[float] = None      # None when a BMP280 is fitted: assumes dry air
    t_stream_c: Optional[float] = None
    pitot_q_pa: Optional[float] = None
    maf_v: Optional[float] = None
    v5: Optional[float] = None


@dataclass(frozen=True)
class FlowResult:
    mass_kg_s: float
    acfm: float                  # actual cubic feet per minute at ambient conditions
    cfm_ref: float               # corrected to the reference test pressure — THE headline number
    scfm_ref: float              # additionally expressed at standard density (DIYFB convention)
    test_inh2o: float
    rho_amb: float
    rho_venturi: float
    reverse_flow: bool           # venturi dp negative: flow is running backwards through it
    below_min_test: bool         # test pressure too low to correct reliably
    pitot_ms: Optional[float] = None
    pitot_fps: Optional[float] = None
    maf_acfm: Optional[float] = None
    maf_cfm_ref: Optional[float] = None
    rho_std: float = float("nan")
    # The primary flow measurement, from whichever source BenchParams.flow_source names.
    # NaN when that sensor has no reading.
    flow_source: str = "venturi"
    flow_acfm: float = float("nan")
    flow_cfm_ref: float = float("nan")

    @property
    def density_k(self) -> float:
        """Atmospheric correction multiplier, see density_correction()."""
        return density_correction(self.rho_amb, self.rho_std)


def _finite(x: Optional[float]) -> bool:
    return x is not None and math.isfinite(x)


def _no_result(inp: Inputs, p: BenchParams) -> FlowResult:
    """What compute() returns when the inputs describe no real air: every flow NaN."""
    nan = float("nan")
    test_ok = _finite(inp.test_pa)
    return FlowResult(mass_kg_s=nan, acfm=nan, cfm_ref=nan, scfm_ref=nan,
                      test_inh2o=inp.test_pa / PA_PER_INH2O if test_ok else nan, rho_amb=nan,
                      rho_venturi=nan, reverse_flow=False,
                      below_min_test=not test_ok or abs(inp.test_pa) < p.min_test_pressure_pa,
                      flow_source=p.flow_source)


def compute(inp: Inputs, p: BenchParams) -> FlowResult:
    # Never raise, whatever arrives: this runs ten times a second on the UI thread. Readings that
    # can't be real air (a negative pressure, a temperature below absolute zero) give NaN flows,
    # which the screen shows as a dash.
    t1 = inp.t_stream_c if _finite(inp.t_stream_c) else inp.t_amb_c
    if not (_finite(inp.baro_pa) and _finite(inp.test_pa) and _finite(inp.t_amb_c) and _finite(t1)
            and inp.baro_pa > 0.0 and inp.baro_pa - inp.test_pa > 0.0
            and min(inp.t_amb_c, t1) > -200.0 and max(inp.t_amb_c, t1) < 500.0):
        return _no_result(inp, p)
    rh = inp.rh_pct if _finite(inp.rh_pct) else 0.0
    pv_amb = vapour_pressure(inp.t_amb_c, rh)
    rho_amb = air_density_pv(inp.baro_pa, inp.t_amb_c, pv_amb)

    # The venturi inlet sits right behind the test piece, so its absolute pressure is
    # barometric minus the test pressure. The water-vapour mole fraction doesn't change as the
    # air expands, so vapour partial pressure scales with total pressure.
    p1 = inp.baro_pa - inp.test_pa
    rho1 = air_density_pv(p1, t1, pv_amb * p1 / inp.baro_pa)
    if not (rho_amb > 0.0 and rho1 > 0.0):
        return _no_result(inp, p)

    dp = inp.venturi_dp_pa
    mdot = venturi_mass_flow(abs(dp), p1, rho1, p.venturi_inlet_d_m, p.venturi_throat_d_m,
                             p.venturi_c)
    acfm = mdot / rho_amb * M3S_TO_CFM

    test = abs(inp.test_pa)
    below_min = test < p.min_test_pressure_pa
    cfm_ref = float("nan") if below_min else correct_to_test_pressure(acfm, test, p.ref_test_pressure_pa)
    rho_std = air_density(p.std_pressure_pa, p.std_temp_c, p.std_rh_pct)
    scfm_ref = cfm_ref * rho_amb / rho_std

    pitot_ms = pitot_fps = None
    if _finite(inp.pitot_q_pa):
        # The pitot sits in the test piece, so its air (and the sensor's) is at about p1 too.
        pitot_ms = pitot_velocity(sdp_pressure_corrected(inp.pitot_q_pa, p1), rho1)
        pitot_fps = pitot_ms * MS_TO_FPS

    maf_acfm = maf_cfm_ref = None
    if p.maf_coeffs and _finite(inp.maf_v):
        mdot_maf = maf_kg_per_h(inp.maf_v, p.maf_coeffs, inp.v5, p.maf_vcc_correction) / 3600.0
        mdot_maf *= p.maf_factor
        maf_acfm = mdot_maf / rho_amb * M3S_TO_CFM
        maf_cfm_ref = (float("nan") if below_min
                       else correct_to_test_pressure(maf_acfm, test, p.ref_test_pressure_pa))

    if p.flow_source == "maf":
        flow_acfm = maf_acfm if maf_acfm is not None else float("nan")
        flow_cfm_ref = maf_cfm_ref if maf_cfm_ref is not None else float("nan")
    else:
        flow_acfm, flow_cfm_ref = acfm, cfm_ref

    return FlowResult(
        mass_kg_s=mdot,
        acfm=acfm,
        cfm_ref=cfm_ref,
        scfm_ref=scfm_ref,
        test_inh2o=inp.test_pa / PA_PER_INH2O,
        rho_amb=rho_amb,
        rho_venturi=rho1,
        reverse_flow=dp < 0.0,
        below_min_test=below_min,
        pitot_ms=pitot_ms,
        pitot_fps=pitot_fps,
        maf_acfm=maf_acfm,
        maf_cfm_ref=maf_cfm_ref,
        rho_std=rho_std,
        flow_source=p.flow_source,
        flow_acfm=flow_acfm,
        flow_cfm_ref=flow_cfm_ref,
    )
