import math

import pytest

from flowbench import physics as ph

BOSCH_0280218067 = (0.970294436, -0.078166434, 0.000138556, -8.51019e-08,
                    3.12389e-11, -5.15648e-15, 3.82478e-19)


def params(**kw):
    base = dict(
        venturi_inlet_d_m=0.0508, venturi_throat_d_m=0.0305, venturi_c=0.98,
        ref_test_pressure_pa=28 * ph.PA_PER_INH2O,
        std_temp_c=25.0, std_pressure_pa=100000.0, std_rh_pct=0.0,
        maf_coeffs=BOSCH_0280218067,
    )
    base.update(kw)
    return ph.BenchParams(**base)


# ---------------------------------------------------------------- air
def test_dry_air_density_at_20c_sea_level():
    assert ph.air_density(101325, 20.0, 0.0) == pytest.approx(1.2041, abs=1e-4)


def test_humid_air_is_less_dense():
    dry = ph.air_density(101325, 30.0, 0.0)
    wet = ph.air_density(101325, 30.0, 100.0)
    assert wet < dry
    assert (dry - wet) / dry == pytest.approx(0.017, abs=0.003)   # ~1.7 % at 30 degC


def test_saturation_pressure_at_20c():
    assert ph.saturation_vapour_pressure(20.0) == pytest.approx(2339, rel=0.005)


# ---------------------------------------------------------------- venturi
def test_expansibility_tends_to_one_for_tiny_dp():
    assert ph.venturi_expansibility(0.6, 1.0 - 1e-7) == pytest.approx(1.0, abs=1e-6)


def test_expansibility_below_one_for_real_dp():
    eps = ph.venturi_expansibility(0.6, 0.95)
    assert 0.95 < eps < 1.0


@pytest.mark.parametrize("mdot", [0.005, 0.02, 0.05])
def test_venturi_round_trip(mdot):
    p1, rho1 = 94000.0, 1.12
    dp = ph.venturi_dp_for_mass_flow(mdot, p1, rho1, 0.0508, 0.0305, 0.98)
    assert ph.venturi_mass_flow(dp, p1, rho1, 0.0508, 0.0305, 0.98) == pytest.approx(mdot, rel=1e-6)


def test_venturi_zero_and_negative_dp():
    assert ph.venturi_mass_flow(0.0, 94000, 1.12, 0.05, 0.03, 0.98) == 0.0
    assert ph.venturi_mass_flow(-50.0, 94000, 1.12, 0.05, 0.03, 0.98) == 0.0


# ---------------------------------------------------------------- calibration plug
def test_one_inch_plug_at_28_inches_flows_about_68_cfm():
    """Hand calc: Cd 0.60, 1.000" sharp-edged hole, 28" H2O, 20 degC dry sea-level air."""
    rho = ph.air_density(101325, 20.0, 0.0)
    dp = 28 * ph.PA_PER_INH2O
    mdot = ph.orifice_mass_flow(dp, 101325, rho, 0.0254, 0.60)
    cfm = mdot / rho * ph.M3S_TO_CFM
    assert cfm == pytest.approx(68.1, abs=0.3)


def test_calibrated_coefficient_is_a_ratio():
    assert ph.calibrated_coefficient(0.98, 1.0, 1.05) == pytest.approx(0.98 / 1.05)
    with pytest.raises(ValueError):
        ph.calibrated_coefficient(0.98, 1.0, 0.0)


# ---------------------------------------------------------------- corrections
def test_correct_25_to_28_inches():
    out = ph.correct_to_test_pressure(100.0, 25 * ph.PA_PER_INH2O, 28 * ph.PA_PER_INH2O)
    assert out == pytest.approx(105.83, abs=0.01)


def test_correction_rejects_zero_test_pressure():
    assert math.isnan(ph.correct_to_test_pressure(100.0, 0.0, 6967.0))


# ---------------------------------------------------------------- pitot
def test_pitot_500pa_ceiling_is_about_29_ms():
    assert ph.pitot_velocity(500.0, 1.2) == pytest.approx(28.87, abs=0.01)


def test_pitot_keeps_sign():
    assert ph.pitot_velocity(-100.0, 1.2) < 0


def test_sdp_correction_matches_sensirion_example():
    # SDP Signal Compensation app note, section 3.1: 40 Pa read at 750 m (925 mbar) is 41.8 Pa.
    assert ph.sdp_pressure_corrected(40.0, 92500.0) == pytest.approx(41.8, abs=0.05)
    assert ph.sdp_pressure_corrected(40.0, 96600.0) == pytest.approx(40.0)


def test_compute_corrects_the_pitot_for_test_pressure():
    """At 28" the pitot's air is ~7 kPa below atmospheric, and the sensor reads ~6 % low there."""
    baro, test_pa, t = 98200.0, 28 * ph.PA_PER_INH2O, 25.0
    r = ph.compute(ph.Inputs(test_pa, 400.0, baro, t, rh_pct=0.0, pitot_q_pa=300.0), params())
    p1 = baro - test_pa
    q_true = 300.0 * 96600.0 / p1
    assert r.pitot_ms == pytest.approx(math.sqrt(2 * q_true / ph.air_density(p1, t, 0.0)))
    assert q_true / 300.0 == pytest.approx(1.059, abs=0.001)


# ---------------------------------------------------------------- atmospheric correction
def test_density_correction_takes_the_weather_out():
    """The same part on a dense day passes less volume; the correction gives it back."""
    rho_std = ph.air_density(100000, 25.0, 0.0)
    q_std = 100.0
    for p_pa, t_c in ((95000, 30.0), (103000, 5.0)):
        rho = ph.air_density(p_pa, t_c, 0.0)
        q_measured = q_std * math.sqrt(rho_std / rho)      # Q goes as 1/sqrt(rho) at fixed dP
        assert q_measured * ph.density_correction(rho, rho_std) == pytest.approx(q_std)


# ---------------------------------------------------------------- MAF air temperature (Bosch NTC)
def test_ntc_matches_bosch_table():
    assert ph.ntc_temperature_c(2420.0) == pytest.approx(20.0)
    assert ph.ntc_temperature_c(2000.0) == pytest.approx(25.0, abs=0.2)   # "2.00 kOhm at 25 degC"
    assert ph.ntc_temperature_c(5499.0) == pytest.approx(0.0)
    assert ph.ntc_temperature_c(1e6) is None and ph.ntc_temperature_c(10.0) is None


def test_divider_gives_back_the_thermistor():
    r_ntc, rp, vtop = 2000.0, 10000.0, 3.29
    v = vtop * r_ntc / (r_ntc + rp)
    assert ph.divider_resistance(v, vtop, rp) == pytest.approx(r_ntc)
    assert ph.divider_resistance(vtop, vtop, rp) is None    # open: no sensor fitted
    assert ph.divider_resistance(0.0, vtop, rp) is None     # shorted


def test_flow_source_picks_the_maf():
    inp = ph.Inputs(test_pa=6967.0, venturi_dp_pa=0.0, baro_pa=101325, t_amb_c=20.0, maf_v=2.0, v5=5.0)
    r = ph.compute(inp, params(flow_source="maf"))
    assert r.flow_acfm == pytest.approx(r.maf_acfm) and r.flow_acfm > 0
    assert ph.compute(inp, params()).flow_acfm == 0.0   # venturi, which reads nothing here


# ---------------------------------------------------------------- MAF (DIYFB polynomial)
def test_maf_full_scale_matches_diyfb_rating():
    # mafdata.h lists 1805 kg/h max for 0280218067; the polynomial at 5 V lands close to it.
    assert ph.maf_kg_per_h(5.0, BOSCH_0280218067, 5.0) == pytest.approx(1823, abs=5)


def test_maf_mid_scale():
    assert ph.maf_kg_per_h(2.5, BOSCH_0280218067, 5.0) == pytest.approx(152, abs=2)


def test_maf_never_negative():
    for v in (0.0, 0.3, 0.6, 0.9):
        assert ph.maf_kg_per_h(v, BOSCH_0280218067, 5.0) >= 0.0


def test_maf_supply_correction_matches_diyfb():
    # DIYFB: volts * 5.0 / rail. A 4.8 V rail makes 2.4 V read like 2.5 V.
    assert ph.maf_kg_per_h(2.4, BOSCH_0280218067, 4.8) == pytest.approx(
        ph.maf_kg_per_h(2.5, BOSCH_0280218067, 5.0))


# ---------------------------------------------------------------- end to end
def test_compute_recovers_a_known_flow():
    """Build readings from a known 100 ACFM, then check compute() gets it back."""
    p = params()
    baro, t, rh = 101325.0, 22.0, 40.0
    test_pa = 28 * ph.PA_PER_INH2O
    pv = ph.vapour_pressure(t, rh)
    rho_amb = ph.air_density_pv(baro, t, pv)
    p1 = baro - test_pa
    rho1 = ph.air_density_pv(p1, t, pv * p1 / baro)
    mdot = 100.0 / ph.M3S_TO_CFM * rho_amb
    dp = ph.venturi_dp_for_mass_flow(mdot, p1, rho1, p.venturi_inlet_d_m,
                                     p.venturi_throat_d_m, p.venturi_c)

    r = ph.compute(ph.Inputs(test_pa=test_pa, venturi_dp_pa=dp, baro_pa=baro,
                             t_amb_c=t, rh_pct=rh), p)
    assert r.acfm == pytest.approx(100.0, rel=1e-6)
    assert r.cfm_ref == pytest.approx(100.0, rel=1e-6)   # already at 28"
    assert r.test_inh2o == pytest.approx(28.0)
    assert not r.reverse_flow and not r.below_min_test


def test_compute_flags_low_test_pressure():
    r = ph.compute(ph.Inputs(test_pa=100.0, venturi_dp_pa=50.0, baro_pa=101325, t_amb_c=20), params())
    assert r.below_min_test and math.isnan(r.cfm_ref)


def test_compute_flags_reverse_flow():
    r = ph.compute(ph.Inputs(test_pa=6000.0, venturi_dp_pa=-400.0, baro_pa=101325, t_amb_c=20), params())
    assert r.reverse_flow and r.acfm > 0


def test_compute_missing_humidity_assumes_dry():
    a = ph.compute(ph.Inputs(6000.0, 400.0, 101325, 20.0, rh_pct=None), params())
    b = ph.compute(ph.Inputs(6000.0, 400.0, 101325, 20.0, rh_pct=0.0), params())
    assert a.acfm == pytest.approx(b.acfm)


# ---------------------------------------------------------------- nonsense in, no crash out
# A garbled BME280 read (baro 0, or 480 degC) once reached compute() on the bench: sqrt of a
# negative density raised, the UI loop stopped, and the screen froze. Now: NaN flows, no exception.
@pytest.mark.parametrize("inp", [
    ph.Inputs(test_pa=20.0, venturi_dp_pa=0.0, baro_pa=0.0, t_amb_c=20.0, pitot_q_pa=3.0),
    ph.Inputs(test_pa=20.0, venturi_dp_pa=0.0, baro_pa=10.0, t_amb_c=20.0, pitot_q_pa=3.0),
    ph.Inputs(test_pa=7000.0, venturi_dp_pa=500.0, baro_pa=101325.0, t_amb_c=480.0, rh_pct=250.0,
              pitot_q_pa=100.0, maf_v=2.0, v5=5.0),
    ph.Inputs(test_pa=7000.0, venturi_dp_pa=500.0, baro_pa=101325.0, t_amb_c=-300.0, pitot_q_pa=100.0),
    ph.Inputs(test_pa=float("nan"), venturi_dp_pa=0.0, baro_pa=101325.0, t_amb_c=20.0, pitot_q_pa=3.0),
    ph.Inputs(test_pa=7000.0, venturi_dp_pa=2e6, baro_pa=101325.0, t_amb_c=20.0),
])
def test_impossible_air_gives_no_flow_rather_than_an_exception(inp):
    for source in ("venturi", "maf"):
        r = ph.compute(inp, params(flow_source=source))
        assert not math.isfinite(r.flow_acfm) or r.flow_acfm >= 0
        assert r.pitot_fps is None or not math.isfinite(r.pitot_fps) or abs(r.pitot_fps) < 1e4
        r.density_k                                     # the STD AIR factor mustn't raise either


def test_pitot_and_density_guards():
    assert math.isnan(ph.pitot_velocity(100.0, -1.2))
    assert math.isnan(ph.pitot_velocity(float("nan"), 1.2))
    assert math.isnan(ph.density_correction(-0.1, 1.18))
    assert math.isnan(ph.venturi_mass_flow(500.0, 400.0, 1.2, 0.0508, 0.0305, 0.98))
