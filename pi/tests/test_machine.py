"""Stepper valves, the swirl meter and pump status: the commands they send, and what they
make of the ESP32's replies."""

import dataclasses
import shutil
import time
from pathlib import Path

import pytest

from flowbench.link import Simulator
from flowbench.machine import AxisConfig, Steppers, Swirl, convert, pump_status
from flowbench.settings import Settings

CONFIG = Path(__file__).resolve().parent.parent / "config.yaml"

LIFT = {"axis": 1, "name": "Valve lift", "units": "in", "decimals": 3, "steps_per_unit": 1000,
        "min": 0.0, "max": 0.5, "home_end": "min", "speed": 0.2, "home_speed": 0.1,
        "jog": [0.001, 0.010, 0.050], "enable_level": 1, "limit_active": "LOW", "role": "lift"}
GATE = {"axis": 2, "name": "Bleed gate", "units": "%", "decimals": 1, "steps_per_unit": 40,
        "min": 0, "max": 100, "home_end": "max", "reverse": True, "speed": 25, "jog": [1, 5, 25]}


def bank(*axes):
    sent = []
    return Steppers(sent.append, list(axes) or [LIFT, GATE]), sent


def homed(st, n):
    """Run a HOME through to the switch, as the firmware reports it."""
    st.home(n)
    st.on_event({"type": "move", "axis": n, "pos": 0, "reason": "limit"})


def test_config_and_units():
    st, _ = bank()
    assert set(st.axes) == {1, 2} and st.lift_axis() == 1
    # Valve lift: switch at 0 (min), positive steps open it.
    assert st.home_dir(1) == -1
    assert st.to_units(1, 250) == pytest.approx(0.25) and st.to_steps(1, 0.25) == 250
    # Bleed gate: switch at 100 % (max), and positive steps close it (reverse): the switch lies
    # toward negative steps, and moving away from it brings the number down.
    assert st.home_value(2) == 100 and st.home_dir(2) == -1
    assert st.to_units(2, 400) == pytest.approx(90.0)
    assert st.to_steps(2, 90.0) == 400
    a = AxisConfig.from_cfg({"axis": 1, "min": 5, "max": 1, "limit_active": "high", "enable_level": 0})
    assert (a.min, a.max, a.limit_active, a.enable_level, a.name) == (1, 5, "HIGH", 0, "Stepper 1")
    assert Steppers(lambda c: None, [{"axis": 3}]).axes == {}            # the board has two


def test_configure_sends_each_switch_polarity():
    st, sent = bank(LIFT, dict(GATE, limit_active="HIGH"))
    st.configure()
    assert sent == ["LIMPOL 1 LOW", "LIMPOL 2 HIGH"]


def test_a_jog_enables_the_driver_then_moves():
    st, sent = bank()
    st.on_sample({"pos1": 0, "pos2": 0, "mov": 0, "lim": 3})
    assert st.jog(1, 0.010) is None
    assert sent == ["ENA 1 1", "MOVE 1 10 200"]          # 0.010 in x 1000 steps/in, 0.2 in/s
    assert st.state[1].moving and st.state[1].enabled is True
    assert st.jog(1, 0.010) == "Valve lift is already moving"
    st.on_event({"type": "move", "axis": 1, "pos": 10, "reason": "done"})
    st.jog(1, -0.001)
    assert sent[-1] == "MOVE 1 -1 200"                    # enabled already: no second ENA


def test_nothing_moves_without_a_position():
    st, sent = bank()
    assert "position" in st.jog(1, 0.01) and sent == []


def test_go_to_needs_a_home_and_stays_inside_the_travel():
    st, sent = bank()
    st.on_sample({"pos1": 123, "pos2": 0, "mov": 0, "lim": 3})
    assert "HOME" in st.go_to(1, 0.2) and sent == []
    st.home(1)
    assert sent == ["ENA 1 1", "HOME 1 -1 100 1625"]     # toward the switch, 0.1 in/s, 1.25 x travel + 1000
    assert st.state[1].homing and not st.state[1].homed
    note, sev = st.on_event({"type": "move", "axis": 1, "pos": 0, "reason": "limit"})
    assert sev == "good" and "homed" in note and st.state[1].homed and st.position(1) == 0.0
    assert st.go_to(1, 0.2) is None and sent[-1] == "MOVE 1 200 200"
    st.on_event({"type": "move", "axis": 1, "pos": 200, "reason": "done"})
    assert "outside" in st.go_to(1, 0.6)
    st.go_to(1, 0.2)
    assert sent[-1] == "MOVE 1 200 200" and st.state[1].last == "Already at 0.200 in"


def test_jogs_stop_at_the_ends_once_homed():
    st, sent = bank()
    st.on_sample({"pos1": 0, "pos2": 0, "mov": 0, "lim": 3})
    homed(st, 1)
    st.on_sample({"pos1": 490, "mov": 0, "lim": 1})
    st.jog(1, 0.050)
    assert sent[-1] == "MOVE 1 10 200"                    # clipped to the 0.5 in end
    st.on_event({"type": "move", "axis": 1, "pos": 500, "reason": "done"})
    assert "max end" in st.jog(1, 0.010)


def test_sitting_on_the_switch_it_wont_push_into_it():
    st, sent = bank()
    st.on_sample({"pos1": 0, "pos2": 0, "mov": 0, "lim": 0b10})   # switch 1 input low: reached
    assert st.at_limit(1) and not st.at_limit(2)
    assert "limit switch" in st.jog(1, -0.010) and sent == []
    assert st.jog(1, +0.010) is None                       # away from it is fine


def test_freeing_the_driver_forgets_the_home():
    st, sent = bank()
    st.on_sample({"pos1": 0, "pos2": 0, "mov": 0, "lim": 3})
    homed(st, 1)
    st.enable(1, False)
    assert sent[-1] == "ENA 1 0" and not st.state[1].homed and st.state[1].last_sev == "warn"


def test_a_restart_forgets_homes_and_resends_polarity():
    st, sent = bank()
    st.on_sample({"pos1": 0, "pos2": 0, "mov": 0, "lim": 3})
    homed(st, 1)
    sent.clear()
    note, sev = st.on_event({"type": "boot"})
    assert "Valve lift" in note and sev == "warn"
    assert not st.state[1].homed and st.state[1].enabled is False and st.state[1].pos is None
    assert sent == ["LIMPOL 1 LOW", "LIMPOL 2 LOW"]
    assert st.on_event({"type": "boot"}) is None            # nothing was homed: nothing to say


def test_homing_that_never_finds_the_switch():
    st, _ = bank()
    st.on_sample({"pos1": 0, "pos2": 0, "mov": 0, "lim": 3})
    st.home(2)
    note, sev = st.on_event({"type": "move", "axis": 2, "pos": -5000, "reason": "travel"})
    assert sev == "bad" and "J47" in note and not st.state[2].homed and not st.state[2].moving


def test_a_refused_move_is_put_on_the_axis_that_asked():
    st, _ = bank()
    st.on_sample({"pos1": 0, "pos2": 0, "mov": 0, "lim": 3})
    st.jog(2, 5)
    note, sev = st.on_event({"type": "error", "cmd": "MOVE", "msg": "already at the limit switch in that direction"})
    assert note.startswith("Bleed gate:") and sev == "bad" and not st.state[2].moving
    assert st.on_event({"type": "error", "cmd": "RELAY", "msg": "x"}) is None


def test_moving_shows_until_the_board_says_otherwise():
    st, _ = bank()
    st.on_sample({"pos1": 0, "pos2": 0, "mov": 0, "lim": 3})
    st.jog(1, 0.05)
    st.on_sample({"pos1": 0, "mov": 0, "lim": 3})          # sent before the MOVE arrived
    assert st.state[1].moving
    st.state[1].asked_at -= 1.0
    st.on_sample({"pos1": 3, "mov": 0, "lim": 3})          # long after: believe the board
    assert not st.state[1].moving
    st.on_sample({"pos1": 4, "mov": 1, "lim": 3})
    assert st.state[1].moving and st.any_moving()


def test_swirl_rpm_from_the_count_and_the_boards_clock():
    sw = Swirl({"counts_per_rev": 2400})
    # 1200 rpm = 20 rev/s = 48,000 counts/s; samples every 20 ms.
    samples = [{"ms": 1000 + 20 * k, "enc": 960 * k, "_rx": 10.0 + 0.02 * k} for k in range(51)]
    assert sw.rpm(samples) == pytest.approx(1200.0)
    assert Swirl({"counts_per_rev": 2400, "reverse": True}).rpm(samples) == pytest.approx(-1200.0)
    assert sw.rpm(samples[:3]) is None                      # too short a span to say
    rebooted = samples[:20] + [{"ms": 20 * k, "enc": 0, "_rx": 11.0 + 0.02 * k} for k in range(20)]
    assert sw.rpm(rebooted) == pytest.approx(0.0)           # only the stretch since the restart
    sw.zeroed_at = 10.5                                     # an ENC ZERO: older samples don't count
    assert sw.rpm(samples) == pytest.approx(1200.0)
    assert sw.revolutions(4800) == 2.0 and sw.revolutions(None) is None
    sent = []
    sw.zero(sent.append)
    assert sent == ["ENC ZERO"] and sw.zeroed_at > 0


def test_pump_status_reads_the_clamps():
    assert pump_status(True, 9.6, 5.0, 15.0) == ("running", "good")
    assert pump_status(True, 0.02, 1.0, 15.0)[1] == "muted"              # still starting
    assert "no current" in pump_status(True, 0.02, 5.0, 15.0)[0]
    assert pump_status(True, 17.0, 5.0, 15.0)[1] == "bad"
    text, sev = pump_status(False, 8.0, 5.0, 15.0)
    assert sev == "bad" and "stuck" in text
    assert pump_status(False, 8.0, 1.0, 15.0) == ("off", "muted")        # spinning down
    assert pump_status(False, None, 5.0, 15.0) == ("off", "muted")
    assert pump_status(True, None, 5.0, 15.0)[1] == "warn"


def test_unit_conversion_for_the_lift_axis():
    assert convert(0.1, "in", "mm") == pytest.approx(2.54)
    assert convert(2.54, "mm", "IN") == pytest.approx(0.1)
    assert convert(5, "in", "in") == 5 and convert(5, "in", "%") is None


def test_the_shipped_config_parses():
    s = Settings(CONFIG)
    st = Steppers(lambda c: None, s.cfg.get("steppers"))
    assert [a.name for a in st.axes.values()] == ["Valve lift", "Bleed gate"]
    assert Swirl(s.cfg.get("swirl")).counts_per_rev == 2400


def test_simulator_steppers_home_move_and_stop(tmp_path):
    shutil.copy(CONFIG, tmp_path / "config.yaml")
    s = Settings(tmp_path / "config.yaml")
    truth = dataclasses.replace(s.params(), venturi_c=s.cfg["venturi"]["discharge_coefficient"])
    samples, events = [], []
    sim = Simulator(truth, samples.append, events.append)
    sim.AXIS_START = {1: 200, 2: 100}
    sim.__init__(truth, samples.append, events.append)
    st = Steppers(sim.send, [LIFT, GATE])
    sim.start()
    try:
        time.sleep(0.1)
        st.on_sample(samples[-1])
        assert st.state[1].pos == 200 and not st.at_limit(1)
        st.home(1)
        deadline = time.monotonic() + 5
        while not any(e.get("type") == "move" for e in events) and time.monotonic() < deadline:
            time.sleep(0.02)
        move = next(e for e in events if e.get("type") == "move")
        assert move["axis"] == 1 and move["reason"] == "limit" and move["pos"] == 0
        st.on_event(move)
        st.on_sample(samples[-1])
        assert st.state[1].homed and st.at_limit(1)
        st.go_to(1, 0.05)                                   # 50 steps at 200 steps/s
        time.sleep(0.6)
        done = [e for e in events if e.get("type") == "move"][-1]
        assert done["reason"] == "done" and done["pos"] == 50
        assert samples[-1]["pos1"] == 50 and samples[-1]["lim"] & 1   # off the switch: input high
        sim.send("MOVE 2 -100000 2000")
        time.sleep(0.1)
        sim.send("STOP 2")
        stop = [e for e in events if e.get("type") == "move"][-1]
        assert stop["axis"] == 2 and stop["reason"] in ("stop", "limit")
        sim.send("LIMPOL 1 HIGH")
        time.sleep(0.05)
        assert not samples[-1]["lim"] & 1                   # the same switch, read the other way
        sim.send("SCAN")
        assert any(e.get("type") == "scan" and 0x28 in e["addr"] for e in events)
    finally:
        sim.stop()
        sim.join(timeout=1)


def test_simulator_swirl_meter_turns_with_the_flow(tmp_path):
    shutil.copy(CONFIG, tmp_path / "config.yaml")
    s = Settings(tmp_path / "config.yaml")
    truth = dataclasses.replace(s.params(), venturi_c=s.cfg["venturi"]["discharge_coefficient"])
    samples, events = [], []
    sim = Simulator(truth, samples.append, events.append)
    sim.hint(vac_on=False)
    sim.start()
    try:
        time.sleep(0.2)
        assert samples[-1]["enc"] == 0
        sim.send("RELAY 1 ON")
        time.sleep(0.6)
        rpm = Swirl({"counts_per_rev": 2400}).rpm(samples[-20:])
        assert rpm is not None and rpm > 500
        before = samples[-1]["enc"]
        sim.send("ENC ZERO")
        time.sleep(0.05)
        assert samples[-1]["enc"] < before / 4               # started again from 0
    finally:
        sim.stop()
        sim.join(timeout=1)
