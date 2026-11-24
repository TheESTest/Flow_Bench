"""Motor relays: keep-alive, and the rules that stop a motor running or restarting unasked."""

import dataclasses
import shutil
import time
from pathlib import Path

from flowbench import physics as ph
from flowbench.link import EspLink, Simulator
from flowbench.relays import Relays
from flowbench.settings import Settings

CONFIG = Path(__file__).resolve().parent.parent / "config.yaml"


def bank():
    sent = []
    return Relays(sent.append, [{"channel": 1, "name": "Vacuum"}, {"channel": 2}]), sent


def test_on_is_kept_alive_and_off_is_not():
    r, sent = bank()
    r.set(1, True, now=0.0)
    assert sent == ["RELAY 1 ON"] and r.is_on(1)
    r.tick(2.0)
    assert sent == ["RELAY 1 ON"]                     # not yet
    r.tick(3.1)
    assert sent == ["RELAY 1 ON", "RELAY 1 ON"]       # well inside the firmware's 10 s hold
    r.set(1, False, now=4.0)
    r.tick(20.0)
    assert sent[-1] == "RELAY 1 OFF" and len(sent) == 3


def test_an_esp32_restart_never_restarts_the_motor():
    r, sent = bank()
    r.set(1, True, now=0.0)
    note = r.on_event({"type": "boot"})
    assert "Vacuum" in note and not r.is_on(1)
    r.tick(10.0)
    assert sent == ["RELAY 1 ON"]                     # nothing re-sent after the restart
    assert r.on_event({"type": "boot"}) is None       # nothing was on: nothing to report


def test_a_dropout_stays_off():
    r, sent = bank()
    r.set(1, True, now=0.0)
    assert "Vacuum" in r.on_event({"type": "relay", "ch": 1, "on": False, "reason": "timeout"})
    r.tick(10.0)
    assert sent == ["RELAY 1 ON"]


def test_losing_12v_switches_off_and_stays_off():
    r, sent = bank()
    r.set(1, True, now=0.0)
    note = r.on_event({"type": "relay", "ch": 1, "on": False, "reason": "12v_lost"})
    assert "Vacuum" in note and "12 V" in note and not r.is_on(1)
    r.tick(10.0)
    assert sent == ["RELAY 1 ON"]                     # no keep-alive: the motor waits for the operator


def test_a_refused_on_is_not_asked_again():
    """No 12 V: the ESP32 refuses ON. The keep-alive must not keep asking, or the motor would
    start by itself the moment the 12 V came back."""
    r, sent = bank()
    r.set(1, True, now=0.0)
    note = r.on_event({"type": "error", "cmd": "RELAY", "ch": 1, "msg": "12 V supply is off: the relays need it"})
    assert "not switched on" in note and "12 V" in note
    r.tick(10.0)
    assert sent == ["RELAY 1 ON"]
    assert r.on_event({"type": "error", "cmd": "RELAY", "ch": 1, "msg": "x"}) is None   # nothing wanted


def test_a_tap_shows_at_once_then_the_esp32_decides():
    r, sent = bank()
    r.on_sample({"rly": 0})
    r.set(1, True, now=0.0)
    assert r.is_on(1)                     # shown on before the ESP32 has answered
    r.on_sample({"rly": 0b1})             # confirmed
    assert r.is_on(1)
    r.set(1, False, now=1.0)
    assert not r.is_on(1)                 # likewise off, though the ESP32 still says on
    r.CONFIRM_S = 0.0                     # the ESP32 never confirmed: believe it, not the tap
    assert r.is_on(1)


def test_the_esp32s_word_wins_and_all_off_covers_everything():
    r, sent = bank()
    r.on_sample({"rly": 0b10})                       # channel 2 on, though nobody here asked
    assert r.is_on(2) and not r.is_on(1) and r.any_on()
    r.all_off(now=0.0)
    assert sent == ["RELAY 2 OFF"]
    assert r.name(2) == "Relay 2"


def test_simulator_vacuum_follows_the_motor_relays_and_drops_out(tmp_path):
    shutil.copy(CONFIG, tmp_path / "config.yaml")
    s = Settings(tmp_path / "config.yaml")
    truth = dataclasses.replace(s.params(), venturi_c=s.cfg["venturi"]["discharge_coefficient"])
    samples, events = [], []
    sim = Simulator(truth, samples.append, events.append)
    sim.RELAY_HOLD_S = 0.4
    sim.hint(vac_on=False)
    sim.start()
    try:
        time.sleep(0.15)
        assert samples[-1]["rly"] == 0 and abs(samples[-1]["hsc0"]) < 100
        sim.send("RELAY 1 ON")
        time.sleep(0.15)
        assert samples[-1]["rly"] == 1
        assert samples[-1]["hsc0"] > 20 * ph.PA_PER_INH2O                # vacuum running
        assert samples[-1]["ct1"] > 5 and samples[-1]["ct2"] < 0.2       # its clamp sees it
        assert {"type": "relay", "ch": 1, "on": True} in events
        sim.send("RELAY 3 ON")
        time.sleep(0.15)
        assert samples[-1]["rly"] == 0b101
        time.sleep(0.5)                                                    # no keep-alive
        assert samples[-1]["rly"] == 0
        assert {e.get("ch") for e in events if e.get("reason") == "timeout"} == {1, 3}
        sim.send("RELAY 5 ON")
        assert events[-1]["type"] == "error"
    finally:
        sim.stop()
        sim.join(timeout=1)


def test_serial_lines_survive_any_chunking():
    """The link now reads whatever bytes have arrived rather than a line at a time."""
    stream = b'{"seq":1}\n{"seq":2}\n{"type":"boot"}\n{"seq":3'
    for size in (1, 3, 7, 64):
        buf, got = b"", []
        for i in range(0, len(stream), size):
            lines, buf = EspLink.split_lines(buf, stream[i:i + size])
            got += lines
        assert got == [b'{"seq":1}', b'{"seq":2}', b'{"type":"boot"}'] and buf == b'{"seq":3'
    assert EspLink.split_lines(b"", b"x" * 9000)[1] == b""      # no newline in sight: dropped


def four():
    sent = []
    return Relays(sent.append, [{"channel": c, "name": f"M{c}"} for c in (1, 2, 3, 4)]), sent


def test_all_on_starts_the_motors_one_at_a_time():
    """Four vacuum motors starting together would add their starting currents on one circuit."""
    r, sent = four()
    assert r.start_all(0.0, 0.5) == [1, 2, 3, 4]
    assert sent == ["RELAY 1 ON"] and r.starting
    r.tick(0.3)
    assert sent == ["RELAY 1 ON"]                          # not yet
    r.tick(0.5)
    r.tick(1.0)
    r.tick(1.6)
    assert sent == ["RELAY 1 ON", "RELAY 2 ON", "RELAY 3 ON", "RELAY 4 ON"]
    assert not r.starting and all(r.is_on(ch) for ch in (1, 2, 3, 4))


def test_all_on_with_no_stagger_and_skipping_the_ones_already_on():
    r, sent = four()
    r.set(2, True, 0.0)
    assert r.start_all(0.0, 0.0) == [1, 3, 4]
    assert sent == ["RELAY 2 ON", "RELAY 1 ON", "RELAY 3 ON", "RELAY 4 ON"] and not r.starting


def test_all_off_part_way_through_stops_everything():
    r, sent = four()
    r.start_all(0.0, 0.5)
    r.tick(0.5)                                            # M1 and M2 running, M3 and M4 waiting
    r.all_off(0.7)
    r.tick(5.0)
    assert not r.starting and not r.any_on()
    assert sent == ["RELAY 1 ON", "RELAY 2 ON", "RELAY 1 OFF", "RELAY 2 OFF"]   # M3, M4 never started


def test_whatever_stops_one_motor_stops_the_rest_starting():
    for event in ({"type": "boot"},
                  {"type": "relay", "ch": 1, "on": False, "reason": "12v_lost"},
                  {"type": "error", "cmd": "RELAY", "ch": 1, "msg": "12 V supply is off"}):
        r, sent = four()
        r.start_all(0.0, 0.5)
        r.on_event(event)
        r.tick(5.0)
        assert not r.starting and "RELAY 2 ON" not in sent, event


def test_cancelling_a_start_keeps_the_running_ones_running():
    r, sent = four()
    r.start_all(0.0, 0.5)
    r.tick(0.5)
    r.cancel_start()                                       # the link dropped
    r.tick(5.0)
    assert r.is_on(1) and r.is_on(2) and not r.wanted[3] and "RELAY 3 ON" not in sent
