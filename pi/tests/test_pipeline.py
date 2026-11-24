"""End-to-end: simulator -> JSON-shaped samples -> zero -> average -> physics.

The simulator builds its raw readings by inverting the same physics, with deliberate sensor
offsets. If zeroing, channel mapping, averaging and compute() all agree, the bench reads back
the flow the simulator was told to produce.
"""

import dataclasses
import math
import shutil
import time
from pathlib import Path

import pytest

from flowbench import physics as ph
from flowbench.link import Simulator
from flowbench.recorder import average, make_point, stability_pct
from flowbench.session import FlowTest
from flowbench.settings import SOURCES, Settings

CONFIG = Path(__file__).resolve().parent.parent / "config.yaml"


@pytest.fixture
def settings(tmp_path):
    """Every sensor fitted, so these tests exercise the venturi and pitot maths too."""
    cfg = tmp_path / "config.yaml"
    shutil.copy(CONFIG, cfg)            # state.json lands in tmp_path, not the real folder
    s = Settings(cfg)
    s.cfg["sensors"] = {"pitot": True, "venturi": True}
    return s


@pytest.fixture
def bench(tmp_path):
    """The 2 Oct bench: the MAF and one test-pressure Honeywell, nothing else (no pitot)."""
    cfg = tmp_path / "config.yaml"
    shutil.copy(CONFIG, cfg)
    s = Settings(cfg)
    s.cfg["sensors"]["pitot"] = False
    return s


def truth(settings):
    """The simulated venturi's physical C, taken from config — never from calibrated state."""
    return dataclasses.replace(settings.params(),
                               venturi_c=settings.cfg["venturi"]["discharge_coefficient"])


def collect(settings, seconds, lift_in=None, vac_on=True, plug=None):
    samples = []
    sim = Simulator(truth(settings), samples.append, lambda e: None)
    sim.hint(lift_in=lift_in, vac_on=vac_on, plug=plug)
    sim.start()
    time.sleep(seconds)
    sim.stop()
    sim.join(timeout=1)
    return samples


def expected_acfm(lift_in):
    return Simulator.PEAK_ACFM * (1 - math.exp(-lift_in / 0.22))


def test_zero_then_record_recovers_simulated_flow(settings):
    # 1. vac off -> zero
    off = average(collect(settings, 0.6, vac_on=False))
    settings.set_zero({s: off[s] for s in SOURCES})
    assert settings.state_path.exists()

    # 2. vac on at 0.300" -> record
    samples = collect(settings, 1.0, lift_in=0.300)
    assert len(samples) > 30
    r = ph.compute(settings.inputs(average(samples)), settings.params())

    assert r.test_inh2o == pytest.approx(28.0, abs=0.3)
    assert r.cfm_ref == pytest.approx(expected_acfm(0.300), rel=0.03)
    assert r.maf_cfm_ref == pytest.approx(r.cfm_ref, rel=0.03)   # MAF agrees with venturi
    assert r.pitot_fps > 0


def test_without_zero_offsets_bias_the_reading(settings):
    """Sanity check that the test above is actually exercising the zero step."""
    # Generated at t = 0, where the simulated test pressure has no slow wobble, so the only
    # thing between the reading and 28" is the offset plus noise averaged over 300 samples.
    sim = Simulator(truth(settings), None, None)
    raw = settings.map_channels(average([sim.sample(k, 0.0, 0.300) for k in range(300)]))
    # Simulator bakes in +18 Pa on hsc0 — visible when not zeroed.
    assert raw["test_pa"] - 28 * ph.PA_PER_INH2O == pytest.approx(Simulator.OFFSETS["hsc0"], abs=4)


def test_calibration_recovers_a_wrong_coefficient(settings):
    """Start with C deliberately 5 % wrong; a plug calibration should put it back."""
    off = average(collect(settings, 0.5, vac_on=False))
    settings.set_zero({s: off[s] for s in SOURCES})
    true_c = settings.venturi_c
    settings.set_calibration(true_c * 1.05, None)

    r = ph.compute(settings.inputs(average(collect(settings, 0.8, lift_in=0.300))), settings.params())
    # Pretend the plug's reference flow is the simulator's truth.
    mdot_ref = expected_acfm(0.300) / ph.M3S_TO_CFM * r.rho_amb
    c_new = ph.calibrated_coefficient(settings.venturi_c, mdot_ref, r.mass_kg_s)
    assert c_new == pytest.approx(true_c, rel=0.02)


def test_plug_calibration_through_the_app_math(settings):
    """Mirror FlowBenchApp._finish_plug: plug fitted, bench deliberately 5 % off, and the
    plug's orifice equation pulls C back to the simulated venturi's true value."""
    off = average(collect(settings, 0.5, vac_on=False))
    settings.set_zero({s: off[s] for s in SOURCES})
    true_c = settings.venturi_c
    settings.set_calibration(true_c * 0.95, None)

    plug = settings.cfg["plugs"][2]                           # the 1.000" plug
    params = settings.params()
    inp = settings.inputs(average(collect(settings, 0.8, plug=plug)))
    r = ph.compute(inp, params)
    mdot_ref = ph.orifice_mass_flow(inp.test_pa, inp.baro_pa, r.rho_amb,
                                    plug["diameter_in"] * 0.0254, plug["cd"])
    c_new = ph.calibrated_coefficient(params.venturi_c, mdot_ref, r.mass_kg_s)
    assert c_new == pytest.approx(true_c, rel=0.01)
    # And the 1" plug itself should read ~68 CFM at 28" — the hand-calc from test_physics.
    assert r.cfm_ref * true_c / params.venturi_c == pytest.approx(68, abs=2)


def test_demo_test_through_the_app_path(settings, tmp_path):
    """--demo: every point goes through make_point into a FlowTest, exactly as RECORD does.
    Port 1 (+5.5 %) must come out as a real gain at every pressure; Port 2 (+1 %) small."""
    settings.state["zero"] = dict(Simulator.OFFSETS)   # what --demo does instead of ZERO
    test = FlowTest(tmp_path)
    for spec in Simulator(truth(settings), None, None).demo_test():       # the real 3 s captures
        run = test.new_run(spec["name"], spec["mode"])
        for target, d, samples in spec["points"]:
            p, r, err = make_point(settings, samples, target, d, spec["mode"])
            assert err is None
            assert p.test_inh2o == pytest.approx(target, rel=0.02)     # pressure follows the target
            assert p.x == pytest.approx(p.test_inh2o)                 # plotted at the measured pressure
            run.upsert(p)
    assert [len(test.group_runs(r)) for r in test.runs[::3]] == [3, 3, 2]
    base, n_base, groups = test.compare("pressure", std_air=True)
    assert base == "Stock" and n_base == 3
    port1, port2 = groups
    assert port1["mean_pct"] == pytest.approx(5.5, abs=1.5)
    assert all(r["real"] for r in port1["rows"])
    assert abs(port2["mean_pct"]) < 3.0
    stock = test.group_points(test.groups("pressure")["Stock"], "pressure", False)
    flows = [v["stats"].mean for v in stock.values()]
    assert flows == sorted(flows)                                       # more pressure, more flow
    assert test.save().joinpath("test.json").exists()


def test_points_carry_their_key_and_need_the_main_sensor(settings):
    off = average(collect(settings, 0.4, vac_on=False))
    settings.set_zero({s: off[s] for s in SOURCES})
    samples = collect(settings, 0.6, lift_in=0.300)
    p, r, err = make_point(settings, samples, 0.3, "Exhaust", "lift")
    assert err is None and (p.key, p.label, p.x) == ("0.300", "0.300", 0.3)
    assert p.cfm("lift", False) == pytest.approx(r.flow_cfm_ref)
    assert p.other_cfm("lift", False) == pytest.approx(r.cfm_ref)    # MAF main, venturi as check
    no_maf = [dict(s, maf_v=None) for s in samples]
    p, _r, err = make_point(settings, no_maf, 0.3, "Intake", "lift")
    assert p is None and "MAF" in err


def test_maf_thermistor_is_the_stream_temperature(settings):
    raw = {"iat_v": 3.29 * 2000.0 / 12000.0, "v33": 3.29}       # 2.0 kOhm: 25 degC
    assert settings.maf_air_temp(raw) == pytest.approx(25.0, abs=0.3)
    assert settings.inputs(raw).t_stream_c == pytest.approx(25.0, abs=0.3)
    assert settings.inputs(dict(raw, t_str=30.0)).t_stream_c == 30.0  # a DS18B20 wins
    assert settings.maf_air_temp({"iat_v": 3.29, "v33": 3.29}) is None   # not fitted


def test_simulated_state_is_kept_apart(tmp_path):
    """--simulate and --demo must never rezero or recalibrate the real bench."""
    cfg = tmp_path / "config.yaml"
    shutil.copy(CONFIG, cfg)
    Settings(cfg, "state_sim.json").set_zero({"hsc0": 5.0})
    assert (tmp_path / "state_sim.json").exists()
    assert not (tmp_path / "state.json").exists()


def test_maf_only_bench_ignores_the_removed_sensors(bench):
    """2 Oct: MAF + one pressure sensor. Whatever the ESP32 still reports from a pitot or a
    second Honeywell is ignored, and the MAF alone carries the flow."""
    assert not bench.has_pitot and not bench.has_venturi and bench.flow_source == "maf"
    off = average(collect(bench, 0.4, vac_on=False))
    bench.set_zero({s: off[s] for s in SOURCES})
    samples = collect(bench, 0.6, lift_in=0.300)
    inp = bench.inputs(average(samples))
    assert inp.pitot_q_pa is None and inp.venturi_dp_pa == 0.0
    p, r, err = make_point(bench, samples, 0.3, "Intake", "lift")
    assert err is None and p.pitot_fps is None and p.other_cfm("lift", False) is None
    assert p.cfm("lift", False) == pytest.approx(expected_acfm(0.300), rel=0.04)   # MAF alone


def test_stability(settings):
    samples = collect(settings, 0.6, lift_in=0.200)
    stab = stability_pct(samples, "hsc0")
    assert stab is not None and stab < 2.0   # the simulator holds test pressure steady


def test_impossible_readings_are_left_out_of_averages():
    """One garbled BME280 read (0 Pa, 480 degC) mustn't drag a whole window's average to nonsense."""
    good = {"baro": 101000.0, "t_amb": 21.0, "rh": 40.0, "hsc0": 7000.0, "flags": 0}
    bad = {"baro": 0.0, "t_amb": 480.0, "rh": 250.0, "hsc0": 1e9, "flags": 0}
    avg = average([good] * 9 + [bad])
    assert avg["baro"] == 101000.0 and avg["t_amb"] == 21.0 and avg["rh"] == 40.0 and avg["hsc0"] == 7000.0
    assert average([bad])["baro"] is None
