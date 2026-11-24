"""Motor relays: what the operator wants on, kept alive on the ESP32.

The firmware drops a relay out 10 s after the last RELAY command, so a crashed app or a pulled
USB cable can't leave a motor running, and at once if the 12 V supply goes. This class repeats ON
every few seconds while the operator wants it on, and adds rules of its own:

  - If the ESP32 restarts, whatever it was running stays off until the operator switches it
    back on. A motor never restarts by itself after an interruption.
  - If the ESP32 reports a relay dropped out on its own (no keep-alive, 12 V lost), it stays off.
  - If the ESP32 refuses to switch one on (no 12 V), it's not asked again: otherwise the
    keep-alive would start the motor by itself the moment the 12 V came back.

ALL ON starts the motors one at a time, a moment apart, so their starting currents don't add up
on one circuit. Anything that switches a motor off unasked (a restart, a refusal, the link
dropping), and ALL OFF, cancels the motors still waiting to start.
"""

from __future__ import annotations

import time
from typing import Callable, Optional

# Why the ESP32 switched a relay off by itself, as the operator should read it.
REASONS = {
    "timeout": "the ESP32 stopped hearing from the app",
    "12v_lost": "the 12 V supply dropped",
    "reboot": "the ESP32 restarted",
}


class Relays:
    KEEPALIVE_S = 3.0      # well inside the firmware's 10 s hold
    CONFIRM_S = 1.5        # how long a tap shows before the ESP32 must have confirmed it

    def __init__(self, send: Callable[[str], None], channels: Optional[list]):
        self.send = send
        self.channels = [{"channel": int(c["channel"]), "name": str(c.get("name") or f"Relay {c['channel']}")}
                         for c in (channels or [])]
        self.wanted = {c["channel"]: False for c in self.channels}
        self.actual: Optional[int] = None   # bitmask the ESP32 reports; None if it doesn't
        self._sent_at = 0.0
        self._pending: dict = {}            # ch -> (asked state, when): shown until confirmed
        self._to_start: list = []           # ALL ON: channels still waiting their turn
        self._stagger_s = 0.0
        self._next_start = 0.0

    @property
    def starting(self) -> bool:
        """ALL ON is part way through starting the motors."""
        return bool(self._to_start)

    def name(self, ch: int) -> str:
        return next((c["name"] for c in self.channels if c["channel"] == ch), f"Relay {ch}")

    def is_on(self, ch: int) -> bool:
        """What the ESP32 says, once it's saying. Right after a tap, what was asked for, so the
        button answers the touch at once instead of a sample or two later."""
        p = self._pending.get(ch)
        if p is not None:
            on, asked = p
            confirmed = self.actual is not None and bool(self.actual & (1 << (ch - 1))) == on
            if confirmed or time.monotonic() - asked > self.CONFIRM_S:
                del self._pending[ch]
            else:
                return on
        if self.actual is not None:
            return bool(self.actual & (1 << (ch - 1)))
        return self.wanted.get(ch, False)

    def any_on(self) -> bool:
        return any(self.is_on(ch) for ch in self.wanted)

    def set(self, ch: int, on: bool, now: float) -> None:
        self.wanted[ch] = on
        self._pending[ch] = (on, time.monotonic())
        self.send(f"RELAY {ch} {'ON' if on else 'OFF'}")
        self._sent_at = now

    def toggle(self, ch: int, now: float) -> bool:
        on = not self.is_on(ch)
        self.set(ch, on, now)
        return on

    def all_off(self, now: float) -> None:
        self._to_start.clear()
        for ch in self.wanted:
            if self.wanted[ch] or self.is_on(ch):
                self.set(ch, False, now)

    def start_all(self, now: float, stagger_s: float) -> list:
        """ALL ON: every motor that's off, the first now and each next one stagger_s later.
        Returns the channels that will start."""
        self._to_start = [ch for ch in self.wanted if not self.is_on(ch)]
        self._stagger_s = max(0.0, float(stagger_s))
        self._next_start = now
        chans = list(self._to_start)
        self.tick(now)                      # the first one at once
        return chans

    def cancel_start(self) -> None:
        """Forget the motors still waiting to start (the ones already started stay on)."""
        self._to_start.clear()

    def tick(self, now: float) -> None:
        """Call often: starts the next motor of an ALL ON when its turn comes, and repeats ON for
        every relay the operator wants on."""
        while self._to_start and now >= self._next_start:
            ch = self._to_start.pop(0)
            self.set(ch, True, now)
            self._next_start = now + self._stagger_s
            if self._stagger_s > 0:
                break
        if any(self.wanted.values()) and now - self._sent_at >= self.KEEPALIVE_S:
            for ch, on in self.wanted.items():
                if on:
                    self.send(f"RELAY {ch} ON")
            self._sent_at = now

    def on_sample(self, s: dict) -> None:
        r = s.get("rly")
        self.actual = int(r) if isinstance(r, (int, float)) else None

    def on_event(self, e: dict) -> Optional[str]:
        """A message for the operator when something switched off without them asking."""
        t = e.get("type")
        if t == "boot" or (t == "relay" and not e.get("on") and e.get("reason")) or \
                (t == "error" and e.get("cmd") == "RELAY"):
            self._to_start.clear()          # whatever stopped one motor stops the rest starting
        if t == "boot":
            names = [self.name(ch) for ch, on in self.wanted.items() if on]
            for ch in self.wanted:
                self.wanted[ch] = False
            self._pending.clear()
            self.actual = 0
            if names:
                return f"ESP32 restarted — {', '.join(names)} switched off. Switch back on when ready."
        elif t == "relay" and not e.get("on") and e.get("reason"):
            ch = int(e.get("ch", 0))
            self._pending.pop(ch, None)
            if self.wanted.get(ch):
                self.wanted[ch] = False
                why = REASONS.get(e["reason"], str(e["reason"]))
                return f"{self.name(ch)} switched off: {why}"
        elif t == "error" and e.get("cmd") == "RELAY" and e.get("ch"):
            ch = int(e["ch"])
            self._pending.pop(ch, None)
            if self.wanted.get(ch):
                self.wanted[ch] = False
                return f"{self.name(ch)} not switched on: {e.get('msg', 'refused by the ESP32')}"
        return None
