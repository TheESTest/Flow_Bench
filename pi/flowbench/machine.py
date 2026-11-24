"""The bench's moving parts and the meters that watch them: stepper valves, the swirl meter,
and what each pump's current clamp says about it.

No Tk here, so it can be tested without a screen. The app feeds every sample and event from the
ESP32 to a ``Steppers`` and a ``Swirl``, and the controls screen shows what they know.

Steppers. The firmware takes MOVE, HOME, STOP, ENA and LIMPOL, and every sample carries the step
counts (pos1, pos2), which axes are moving (mov) and the limit-switch inputs (lim). Here:
  - Positions are in each axis's own units (config.yaml ``steppers``). They mean something only
    after a HOME, which zeroes the step count at that axis's limit switch.
  - GO TO needs a homed axis and stays inside min..max; so do jogs once homed. Before homing,
    jogs go anywhere, and the firmware stops any move the moment its limit switch closes.
  - A move enables the driver first. Freeing the driver (so the shaft turns by hand) forgets the
    home, because the position can't be trusted afterwards.
  - An ESP32 restart forgets the home and the driver state: the firmware starts with ENA low.

Swirl meter. The encoder on J44 counts x4 in hardware (enc) and its index pulses (encz). RPM is
the change in count over the ESP32's own clock (ms), so it's right on either link.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Callable, Optional

MAX_STEP_HZ = 10000           # the firmware's limit
MOVE_CONFIRM_S = 0.5          # a move just asked for shows as moving until a sample can say so

# Converting the main screen's valve lift into a lift axis's units.
_UNIT_FACTOR = {("in", "mm"): 25.4, ("mm", "in"): 1 / 25.4}


def convert(value: float, from_units: str, to_units: str) -> Optional[float]:
    a, b = from_units.strip().lower(), to_units.strip().lower()
    if a == b:
        return value
    k = _UNIT_FACTOR.get((a, b))
    return value * k if k else None


@dataclass
class AxisConfig:
    """One stepper axis, from config.yaml."""
    axis: int
    name: str
    units: str = "steps"
    decimals: int = 0
    steps_per_unit: float = 1.0
    reverse: bool = False          # positive steps move toward smaller numbers
    min: float = 0.0
    max: float = 10000.0
    home_end: str = "min"          # which end the limit switch is at
    speed: float = 1000.0          # units a second
    home_speed: float = 500.0
    jog: tuple = (1.0, 10.0, 100.0)
    enable_level: int = 1          # the ENA output level that enables the driver
    limit_active: str = "LOW"      # the input level that means "at the switch"
    role: str = ""                 # "lift": the main screen's valve lift can drive it

    @classmethod
    def from_cfg(cls, d: dict) -> "AxisConfig":
        n = int(d["axis"])
        spu = abs(float(d.get("steps_per_unit", 1.0))) or 1.0
        lo, hi = float(d.get("min", 0.0)), float(d.get("max", 10000.0))
        jog = tuple(float(j) for j in (d.get("jog") or (1, 10, 100)) if float(j) > 0) or (1.0,)
        return cls(
            axis=n, name=str(d.get("name") or f"Stepper {n}"), units=str(d.get("units") or "steps"),
            decimals=int(d.get("decimals", 0)), steps_per_unit=spu, reverse=bool(d.get("reverse", False)),
            min=min(lo, hi), max=max(lo, hi),
            home_end="max" if str(d.get("home_end", "min")).lower() == "max" else "min",
            speed=abs(float(d.get("speed", 1000.0 / spu))) or 1.0,
            home_speed=abs(float(d.get("home_speed", d.get("speed", 500.0 / spu)))) or 1.0,
            jog=jog, enable_level=1 if int(d.get("enable_level", 1)) else 0,
            limit_active="HIGH" if str(d.get("limit_active", "LOW")).upper() == "HIGH" else "LOW",
            role=str(d.get("role") or "").lower())

    def fmt(self, value: Optional[float], unit: bool = True) -> str:
        if value is None or not math.isfinite(value):
            return "—"
        return f"{value:,.{self.decimals}f}" + (f" {self.units}" if unit else "")


@dataclass
class AxisState:
    pos: Optional[int] = None          # step count, from the samples
    moving: bool = False
    limit_raw: Optional[bool] = None   # the input is high
    homed: bool = False
    homing: bool = False
    enabled: Optional[bool] = None     # None: not known (the app started with the ESP32 running)
    last: str = ""                     # what happened last, in words
    last_sev: str = "muted"
    asked_at: float = -1e9             # when a move was last asked for


class Steppers:
    def __init__(self, send: Callable[[str], None], axes_cfg: Optional[list]):
        self.send = send
        self.axes = {}
        for d in axes_cfg or []:
            a = AxisConfig.from_cfg(d)
            if a.axis in (1, 2):           # the board has two
                self.axes[a.axis] = a
        self.state = {n: AxisState() for n in self.axes}
        self._last_axis: Optional[int] = None   # the firmware's errors don't name the axis

    # ------------------------------------------------------------ units
    def _sign(self, a: AxisConfig) -> int:
        return -1 if a.reverse else 1

    def home_value(self, n: int) -> float:
        a = self.axes[n]
        return a.min if a.home_end == "min" else a.max

    def to_units(self, n: int, steps: int) -> float:
        a = self.axes[n]
        return self.home_value(n) + self._sign(a) * steps / a.steps_per_unit

    def to_steps(self, n: int, units: float) -> int:
        a = self.axes[n]
        return round((units - self.home_value(n)) * a.steps_per_unit * self._sign(a))

    def position(self, n: int) -> Optional[float]:
        s = self.state[n]
        return None if s.pos is None else self.to_units(n, s.pos)

    def home_dir(self, n: int) -> int:
        """The step direction toward the limit switch."""
        a = self.axes[n]
        return -self._sign(a) if a.home_end == "min" else self._sign(a)

    def _hz(self, a: AxisConfig, speed: float) -> int:
        return int(max(1, min(MAX_STEP_HZ, round(speed * a.steps_per_unit))))

    def at_limit(self, n: int) -> Optional[bool]:
        raw = self.state[n].limit_raw
        return None if raw is None else raw == (self.axes[n].limit_active == "HIGH")

    def any_moving(self) -> bool:
        return any(s.moving for s in self.state.values())

    def lift_axis(self) -> Optional[int]:
        return next((n for n, a in self.axes.items() if a.role == "lift"), None)

    # ------------------------------------------------------------ commands
    # Each returns None when the command went out, or the reason it didn't, for the operator.
    def configure(self) -> None:
        """Tell the firmware each limit switch's polarity: after a restart, and on connecting."""
        for n, a in self.axes.items():
            self.send(f"LIMPOL {n} {a.limit_active}")

    def enable(self, n: int, on: bool) -> Optional[str]:
        a, s = self.axes[n], self.state[n]
        if not on and s.moving:
            return f"{a.name} is moving: STOP it first"
        self.send(f"ENA {n} {a.enable_level if on else 1 - a.enable_level}")
        s.enabled = on
        if not on and s.homed:
            s.homed = False
            self._note(n, "Driver free: the shaft can turn by hand, so HOME again before GO TO", "warn")
        return None

    def _move(self, n: int, steps: int, verb: str) -> None:
        a, s = self.axes[n], self.state[n]
        if s.enabled is not True:
            self.enable(n, True)
        self.send(f"MOVE {n} {steps} {self._hz(a, a.speed)}")
        self._last_axis = n
        s.asked_at = time.monotonic()
        s.moving = True
        self._note(n, verb, "muted")

    def _can_move(self, n: int) -> Optional[str]:
        a, s = self.axes[n], self.state[n]
        if s.moving:
            return f"{a.name} is already moving"
        if s.pos is None:
            return f"No reading from the board yet: {a.name}'s position isn't known"
        return None

    def jog(self, n: int, delta: float) -> Optional[str]:
        a, s = self.axes[n], self.state[n]
        why = self._can_move(n)
        if why:
            return why
        if s.homed:
            here = self.to_units(n, s.pos)
            target = min(a.max, max(a.min, here + delta))
            steps = self.to_steps(n, target) - s.pos
            if steps == 0:
                end = "max" if delta > 0 else "min"
                return f"{a.name} is at its {end} end ({a.fmt(getattr(a, end))})"
        else:
            steps = round(delta * a.steps_per_unit * self._sign(a))
            if steps == 0:
                return f"{a.fmt(abs(delta))} is less than one step"
        # Sitting on the switch, a move toward it would push into it: the firmware can only tell
        # once a HOME has shown it which side the switch is on.
        if self.at_limit(n) and (steps > 0) == (self.home_dir(n) > 0):
            return f"{a.name} is at its limit switch: it can't go further that way"
        self._move(n, steps, f"Moving {'+' if delta > 0 else '−'}{a.fmt(abs(delta))}")
        return None

    def go_to(self, n: int, target: float) -> Optional[str]:
        a, s = self.axes[n], self.state[n]
        why = self._can_move(n)
        if why:
            return why
        if not s.homed:
            return f"{a.name} isn't homed: press HOME first, so its position means something"
        if not a.min <= target <= a.max:
            return f"{a.fmt(target)} is outside {a.name}'s travel ({a.fmt(a.min, False)} to {a.fmt(a.max)})"
        steps = self.to_steps(n, target) - s.pos
        if steps == 0:
            self._note(n, f"Already at {a.fmt(target)}", "good")
            return None
        self._move(n, steps, f"Going to {a.fmt(target)}")
        return None

    def home(self, n: int) -> Optional[str]:
        a, s = self.axes[n], self.state[n]
        if s.moving:
            return f"{a.name} is already moving"
        if s.enabled is not True:
            self.enable(n, True)
        budget = int(min(10_000_000, (a.max - a.min) * a.steps_per_unit * 1.25 + 1000))
        self.send(f"HOME {n} {self.home_dir(n):+d} {self._hz(a, a.home_speed)} {budget}")
        self._last_axis = n
        s.homing, s.homed = True, False
        s.asked_at = time.monotonic()
        s.moving = True
        self._note(n, "Homing: moving to the limit switch", "muted")
        return None

    def stop(self, n: Optional[int] = None) -> None:
        self.send("STOP" if n is None else f"STOP {n}")

    # ------------------------------------------------------------ from the ESP32
    def _note(self, n: int, text: str, sev: str) -> None:
        self.state[n].last, self.state[n].last_sev = text, sev

    def on_sample(self, smp: dict) -> None:
        now = time.monotonic()
        mov, lim = smp.get("mov"), smp.get("lim")
        for n, s in self.state.items():
            p = smp.get(f"pos{n}")
            if isinstance(p, (int, float)):
                s.pos = int(p)
            if isinstance(lim, (int, float)):
                s.limit_raw = bool(int(lim) & (1 << (n - 1)))
            if isinstance(mov, (int, float)):
                moving = bool(int(mov) & (1 << (n - 1)))
                # A sample from before the command reached the board says "idle": not yet news.
                s.moving = moving or (s.moving and now - s.asked_at < MOVE_CONFIRM_S)

    def on_event(self, e: dict) -> Optional[tuple]:
        """(message, severity) for the status line when something happened to an axis."""
        t = e.get("type")
        if t == "boot":
            lost = [a.name for n, a in self.axes.items() if self.state[n].homed or self.state[n].moving]
            for n, a in self.axes.items():
                self.state[n] = AxisState(enabled=a.enable_level == 0)   # ENA starts low
            self.configure()
            if lost:
                return f"ESP32 restarted: {', '.join(lost)} must be homed again", "warn"
            return None
        if t == "move":
            n = int(e.get("axis") or 0)
            if n not in self.axes:
                return None
            a, s = self.axes[n], self.state[n]
            if isinstance(e.get("pos"), (int, float)):
                s.pos = int(e["pos"])
            s.moving = False
            s.asked_at = -1e9
            why = e.get("reason")
            if s.homing:
                s.homing = False
                if why == "limit":
                    s.homed = True
                    msg, sev = f"{a.name} homed: {a.fmt(self.home_value(n))} at the limit switch", "good"
                elif why == "travel":
                    msg, sev = (f"{a.name}: no limit switch within the whole travel. Check the switch "
                                f"(J{46 if n == 1 else 47}), its polarity and home_end in config.yaml", "bad")
                else:
                    msg, sev = f"{a.name}: homing stopped before the switch", "warn"
            elif why == "done":
                msg, sev = f"{a.name} at {a.fmt(self.position(n))}", "good"
            elif why == "limit":
                msg, sev = f"{a.name} stopped at its limit switch", "warn"
            elif why == "stop":
                msg, sev = f"{a.name} stopped at {a.fmt(self.position(n))}", "muted"
            else:
                msg, sev = f"{a.name}: move ended ({why})", "warn"
            self._note(n, msg, sev)
            return msg, sev
        if t == "error" and e.get("cmd") in ("MOVE", "HOME", "ENA", "LIMPOL", "STOP"):
            n = self._last_axis if e.get("cmd") in ("MOVE", "HOME") else None
            name = self.axes[n].name if n in self.axes else "Stepper"
            msg = f"{name}: {e.get('msg', 'refused by the ESP32')}"
            if n in self.state:
                s = self.state[n]
                s.moving = s.homing = False
                s.asked_at = -1e9
                self._note(n, msg, "bad")
            return msg, "bad"
        return None


class Swirl:
    """The swirl meter on the encoder input (J44)."""

    def __init__(self, cfg: Optional[dict]):
        c = cfg or {}
        self.enabled = bool(c.get("enabled", True))
        self.name = str(c.get("name") or "Swirl meter")
        self.counts_per_rev = abs(float(c.get("counts_per_rev", 2400))) or 2400.0
        self.reverse = bool(c.get("reverse", False))
        self.window_s = max(0.2, float(c.get("window_seconds", 1.0)))
        self.zeroed_at = -1e9          # samples older than an ENC ZERO don't count

    def zero(self, send: Callable[[str], None]) -> None:
        send("ENC ZERO")
        self.zeroed_at = time.monotonic()

    def _sign(self) -> int:
        return -1 if self.reverse else 1

    def rpm(self, samples: list) -> Optional[float]:
        """Revolutions a minute across the samples given (oldest first). None if they don't
        span long enough to say."""
        pts = [(s["ms"], s["enc"]) for s in samples
               if isinstance(s.get("ms"), (int, float)) and isinstance(s.get("enc"), (int, float))
               and s.get("_rx", 0.0) > self.zeroed_at + 0.15]
        start = 0
        for i in range(1, len(pts)):
            if pts[i][0] <= pts[i - 1][0]:
                start = i              # the ESP32's clock went back: it restarted
        pts = pts[start:]
        if len(pts) < 2:
            return None
        (t0, c0), (t1, c1) = pts[0], pts[-1]
        if t1 - t0 < 150:
            return None
        return self._sign() * (c1 - c0) / self.counts_per_rev * 60000.0 / (t1 - t0)

    def revolutions(self, count) -> Optional[float]:
        if not isinstance(count, (int, float)):
            return None
        return self._sign() * count / self.counts_per_rev


RUNNING_A = 0.5        # a clamp reading above this means current is flowing
SETTLE_S = 3.0         # the clamps report RMS over 1 s, and a motor takes a moment to start


def pump_status(on: bool, amps: Optional[float], since_change_s: float, overcurrent_a: float) -> tuple:
    """What a pump's current clamp says about it: (text, severity)."""
    if amps is None or not math.isfinite(amps):
        return ("on: no current reading (clamp ADC not answering)", "warn") if on else ("off", "muted")
    if on:
        if amps > overcurrent_a:
            return f"over {overcurrent_a:g} A: something may be choking it", "bad"
        if amps >= RUNNING_A:
            return "running", "good"
        if since_change_s >= SETTLE_S:
            return "on, but no current: pump unplugged, or the clamp isn't on its wire", "warn"
        return "starting…", "muted"
    if amps >= RUNNING_A and since_change_s >= SETTLE_S:
        return f"off, but {amps:.1f} A flowing: relay stuck, or the clamp is on another motor's wire?", "bad"
    return "off", "muted"


@dataclass
class PumpWatch:
    """Remembers when each pump's relay last changed, for pump_status."""
    changed_at: dict = field(default_factory=dict)
    last: dict = field(default_factory=dict)

    def since_change(self, ch: int, on: bool, now: float) -> float:
        if self.last.get(ch) != on:
            self.last[ch] = on
            self.changed_at[ch] = now
        return now - self.changed_at.get(ch, now)
