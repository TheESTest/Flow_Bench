"""Link to the ESP32: reads its JSON lines on background threads.

``EspLink`` talks to real hardware over two links at once, and reconnects each on its own:
    USB   the board's USB-C port (its CP2102N): every sample, 50 a second
    I2C   the backup link on the Pi's pins 3 and 5 (pilink.py): the same lines, samples ~10 a second
The ESP32 sends every line on both. EspLink keeps the first copy of each (samples carry "seq",
everything else "eid") and drops the second, so when one link fails the data keeps coming on
the other without a gap. Commands go over USB while it's delivering, otherwise over I2C.

``Simulator`` produces physically consistent fake samples so the UI can be built and tested
before the parts arrive — run with ``python -m flowbench --simulate``.

Both call the same two callbacks from their own thread:
    on_sample(dict)   one sample: hsc0, sdp, maf_v, v5, baro, t_amb, rh, ct1..ct4, v12, ...
    on_event(dict)    everything else: boot/info/pong lines, and link up/down
Each message gets "_via": "usb" or "i2c", the link it arrived on.
"""

from __future__ import annotations

import json
import math
import random
import re
import threading
import time
from typing import Callable, Optional

from . import physics as ph
from .pilink import DEFAULT_ADDRESS, I2cTransport

SampleCallback = Callable[[dict], None]
EventCallback = Callable[[dict], None]
LineCallback = Callable[[bytes], None]
StateCallback = Callable[[bool, str], None]

VID_CP210X = 0x10C4      # the flow bench PCB: CP2102N USB-UART bridge -> /dev/ttyUSB0
VID_ESPRESSIF = 0x303A   # a bare ESP32-S3 DevKit on its native USB port -> /dev/ttyACM0

# A command word: PING, RELAY, LIMPOL... The ESP32's "unknown command" reply to anything else is
# line noise from a reconnect (SerialTransport.run), not something to show the operator.
COMMAND_WORD = re.compile(r"[A-Z]{2,8}")


def find_port() -> Optional[tuple]:
    """The ESP32's serial port as (device, vid): the PCB's CP2102N first, then a dev board."""
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    ports = list(list_ports.comports())
    for vid in (VID_CP210X, VID_ESPRESSIF):
        for p in ports:
            if p.vid == vid:
                return p.device, vid
    return None


def _port_vid(device: str) -> Optional[int]:
    try:
        from serial.tools import list_ports
        return next((p.vid for p in list_ports.comports() if p.device == device), None)
    except ImportError:
        return None


def split_lines(buf: bytes, chunk: bytes) -> tuple:
    """Add a chunk to the buffer; return (complete lines, what's left over)."""
    *lines, rest = (buf + chunk).split(b"\n")
    if len(rest) > 8192:      # no newline in sight: noise, not a line in progress
        rest = b""
    return lines, rest


class SerialTransport(threading.Thread):
    """The USB link: the ESP32's UART0 through the PCB's CP2102N (or a dev board's native USB).
    port: a device path, or "auto" to find the board (and find it again after a replug)."""

    def __init__(self, port: str, baud: int, on_line: LineCallback, on_state: StateCallback):
        super().__init__(daemon=True, name="esp-usb")
        self.port = port
        self.baud = baud
        self.on_line = on_line
        self.on_state = on_state
        self.device: Optional[str] = None    # the port actually open: what flashing needs
        self.up = False
        self._ser = None
        self._halt = threading.Event()
        self._write_lock = threading.Lock()

    def stop(self) -> None:
        self._halt.set()

    def send(self, command: str) -> bool:
        with self._write_lock:
            if self._ser is None:
                return False
            try:
                self._ser.write((command.strip() + "\n").encode())
                return True
            except Exception:
                return False

    def _state(self, up: bool, msg: str) -> None:
        self.up = up
        self.on_state(up, msg)

    def run(self) -> None:
        import serial   # imported here so --simulate works without pyserial installed

        quiet = False   # "no ESP32 on USB" is said once, not every two seconds
        while not self._halt.is_set():
            if self.port in ("", "auto"):
                found = find_port()
                if not found:
                    if not quiet:
                        self._state(False, "no ESP32 on USB — is the cable a data cable, and the board powered?")
                        quiet = True
                    self._halt.wait(2.0)
                    continue
                device, vid = found
            else:
                device, vid = self.port, _port_vid(self.port)
            try:
                ser = serial.Serial()
                ser.port = device
                ser.baudrate = self.baud
                ser.timeout = 1.0
                if vid == VID_ESPRESSIF:
                    # Native USB: DTR/RTS asserted can reset or bootload the ESP32-S3.
                    ser.dtr = False
                    ser.rts = False
                else:
                    # The PCB's CP2102N drives EN and IO0 through two transistors: both lines
                    # asserted (as the port opens) is "run", and clearing one before the other
                    # would pulse EN and restart the board. So leave both asserted.
                    ser.dtr = True
                    ser.rts = True
                ser.open()
            except Exception as exc:
                if not quiet:
                    self._state(False, f"{device}: {exc}")
                    quiet = True
                self._halt.wait(2.0)
                continue

            quiet = False
            with self._write_lock:
                self._ser = ser
            self.device = device
            self._state(True, device)
            # As its driver starts it, the CP2102N can put a few stray bytes on the ESP32's RX
            # line, and they'd spoil the first command (5 reconnects in 8 on the bench, 17 Nov
            # 2026). A bare newline closes them off as a line of their own; EspLink drops the
            # ESP32's "unknown command" reply to it.
            self.send("")
            self.send("INFO")
            try:
                self._read_loop(ser)
            except Exception as exc:
                self._state(False, f"{device}: {exc}")
                quiet = True
            finally:
                with self._write_lock:
                    self._ser = None
                try:
                    ser.close()
                except Exception:
                    pass
            self._halt.wait(1.0)

    def _read_loop(self, ser) -> None:
        buf = b""
        while not self._halt.is_set():
            # Take whatever has arrived in one call, waiting (up to the timeout) only when
            # nothing has. pyserial's readline() makes one system call per byte: ~13,000 a
            # second at 50 lines/s, which the UI thread then competes with.
            chunk = ser.read(ser.in_waiting or 1)
            if not chunk:
                continue
            lines, buf = split_lines(buf, chunk)
            for raw in lines:
                self.on_line(raw)


class EspLink(threading.Thread):
    """The ESP32 over USB and, when i2c["enabled"], the I2C backup link too. See the module
    docstring. links: which to use (the probe can test one alone)."""

    DEDUP_S = 3.0           # how long a line is remembered: far longer than one link lags the other
    FRESH_S = 2.0           # a link that delivered within this long counts as working

    def __init__(self, port: str, baud: int, on_sample: SampleCallback, on_event: EventCallback,
                 i2c: Optional[dict] = None, links: tuple = ("usb", "i2c")):
        super().__init__(daemon=True, name="esp-link")
        self.on_sample = on_sample
        self.on_event = on_event
        self._halt = threading.Event()
        self._lock = threading.Lock()
        self._seen: dict = {}          # raw line -> when it first arrived
        self._pruned_at = 0.0
        self._usb_seq: Optional[int] = None
        self._up: dict = {}
        self._last_rx: dict = {}
        self.serial: Optional[SerialTransport] = None
        self.i2c: Optional[I2cTransport] = None
        if "usb" in links:
            self.serial = SerialTransport(port, baud, lambda raw: self._on_line("usb", raw),
                                          lambda up, msg: self._on_state("usb", up, msg))
        conf = i2c or {}
        if "i2c" in links and conf.get("enabled", False):
            self.i2c = I2cTransport(lambda raw: self._on_line("i2c", raw),
                                    lambda up, msg: self._on_state("i2c", up, msg),
                                    bus=conf.get("bus", "auto"),
                                    address=int(conf.get("address", DEFAULT_ADDRESS)),
                                    sample_hz=int(conf.get("sample_hz", 10)))

    @staticmethod
    def split_lines(buf: bytes, chunk: bytes) -> tuple:
        return split_lines(buf, chunk)

    @property
    def device(self) -> Optional[str]:
        """The serial port in use: what flashing needs (flashing is USB only)."""
        return self.serial.device if self.serial else None

    def links_up(self) -> dict:
        return {name: bool(self._up.get(name)) for name, t in (("usb", self.serial), ("i2c", self.i2c)) if t}

    def stop(self) -> None:
        self._halt.set()

    def hint(self, **_kw) -> None:
        """Real hardware ignores hints; the simulator uses them."""

    def run(self) -> None:
        transports = [t for t in (self.serial, self.i2c) if t is not None]
        for t in transports:
            t.start()
        self._halt.wait()
        for t in transports:
            t.stop()
        for t in transports:
            t.join(timeout=3.0)    # the serial port must be closed before anyone flashes

    def send(self, command: str) -> None:
        """One link only, or a MOVE would run twice: USB while it's delivering, else I2C."""
        for t in self._route():
            if t.send(command):
                return

    def _route(self) -> list:
        now = time.monotonic()

        def fresh(name: str) -> bool:
            return bool(self._up.get(name)) and now - self._last_rx.get(name, -1e9) < self.FRESH_S
        pairs = [(name, t) for name, t in (("usb", self.serial), ("i2c", self.i2c)) if t is not None]
        return [t for name, t in pairs if fresh(name)] + [t for name, t in pairs if not fresh(name)]

    def _on_state(self, name: str, up: bool, msg: str) -> None:
        with self._lock:
            self._up[name] = up
            via = "+".join(n for n in ("usb", "i2c") if self._up.get(n))
            event = {"type": "link", "up": bool(via), "via": via, "link": name, "link_up": up, "msg": msg,
                     **{n: bool(self._up.get(n)) for n in ("usb", "i2c")}}
            if name == "i2c" and not up and getattr(self.i2c, "miswired", None):
                event["fault"] = "sensor_bus"     # Pi wired to J42/TP8/TP9: the operator must move it
            self.on_event(event)

    def _on_line(self, name: str, raw: bytes) -> None:
        try:
            msg = json.loads(raw.decode("utf-8", errors="replace"))
        except ValueError:
            return     # partial line after a reconnect, boot noise, etc.
        if not isinstance(msg, dict):
            return
        if msg.get("type") == "error" and not COMMAND_WORD.fullmatch(str(msg.get("cmd", ""))):
            return     # the reply to stray bytes after a reconnect, not to a command of ours
        now = time.monotonic()
        with self._lock:
            self._last_rx[name] = now
            sample = "seq" in msg
            if sample and name == "usb":
                # USB carries every sample: a gap in seq there is a real loss. (I2C carries 1 in 5.)
                seq = msg["seq"]
                if self._usb_seq is not None and isinstance(seq, int) and seq != self._usb_seq + 1 and seq > 1:
                    msg["_dropped"] = seq - self._usb_seq - 1
                self._usb_seq = seq if isinstance(seq, int) else None
            if sample or "eid" in msg:
                if raw in self._seen:
                    return                                # the copy from the other link
                self._seen[raw] = now
                if now - self._pruned_at > 1.0:
                    self._pruned_at = now
                    self._seen = {k: t for k, t in self._seen.items() if now - t < self.DEDUP_S}
            msg["_via"] = name
            if sample:
                msg["_rx"] = now
                self.on_sample(msg)
            else:
                if msg.get("type") == "boot":
                    self._usb_seq = None
                self.on_event(msg)


class Simulator(threading.Thread):
    """Fake bench that behaves like the real one.

    The simulated flow follows the lift the operator has entered, so recording a sweep
    produces a realistic-looking flow curve that rises and flattens. During calibration the
    app hints which plug is fitted, and the flow becomes that plug's orifice flow instead.

    ``params.venturi_c`` is the simulated venturi's *physical* coefficient — the truth that
    calibration should recover. Build it from config.yaml, never from calibrated state, or a
    mis-calibrated bench would mis-calibrate the simulated world along with it.
    """

    def __init__(self, params: ph.BenchParams, on_sample: SampleCallback, on_event: EventCallback,
                 rate_hz: int = 50):
        super().__init__(daemon=True, name="simulator")
        self.params = params
        self.on_sample = on_sample
        self.on_event = on_event
        self.period = 1.0 / rate_hz
        self._halt = threading.Event()
        self._lift_in = 0.300
        self._direction = "Intake"
        self._mode = "lift"
        self._target_inh2o = 28.0
        self._vac_on = True
        self._relays = 0                   # relay bitmask, as the firmware reports it
        self._relay_at = 0.0
        self._plug: Optional[dict] = None
        self._port_area_m2 = math.pi / 4 * 0.045 ** 2   # ~45 mm port, for the pitot
        self.rng = random.Random()   # its own, so the demo stays repeatable beside a live simulator
        self._aux_rng = random.Random(1)   # clamp and supply noise: kept off self.rng, so the demo's flows don't change
        # Two stepper axes, each with a limit switch below its start (where the board happened to
        # power up), and a swirl meter that turns with the flow. Commands arrive on the UI thread.
        self._lock = threading.Lock()
        self._axes = {n: {"phys": float(start), "offset": 0.0, "dir": 0, "hz": 0.0, "left": 0.0,
                          "homing": False, "home_dir": 0, "high": False, "last_lim": False}
                      for n, start in self.AXIS_START.items()}
        self._enc = 0.0
        self.enc_counts_per_rev = 2400.0
        self._acfm = 0.0

    AXIS_START = {1: 2400, 2: 1200}    # steps above each simulated limit switch
    SWIRL_RPM_PER_CFM = 12.0

    def stop(self) -> None:
        self._halt.set()

    def _axis_lim(self, a: dict) -> bool:
        """The switch closes at physical step 0 and below. As the firmware sees it: true = reached."""
        return a["phys"] <= 0.0

    def _axis_command(self, cmd: str, parts: list) -> None:
        def err(msg: str) -> None:
            self.on_event({"type": "error", "cmd": cmd, "msg": msg})
        try:
            n = int(parts[1]) if len(parts) > 1 else 0
        except ValueError:
            n = -1
        if cmd == "STOP":
            for k in ([n] if n in self._axes else list(self._axes)):
                a = self._axes[k]
                if a["dir"]:
                    a["dir"] = 0
                    self.on_event({"type": "move", "axis": k, "pos": round(a["phys"] - a["offset"]), "reason": "stop"})
            return
        if n not in self._axes:
            return err(f"{cmd} <1-2> ...")
        a = self._axes[n]
        if cmd == "ENA" and len(parts) == 3 and parts[2] in ("0", "1"):
            return self.on_event({"type": "ok", "cmd": cmd})
        if cmd == "LIMPOL" and len(parts) == 3 and parts[2] in ("LOW", "HIGH"):
            a["high"] = parts[2] == "HIGH"
            return self.on_event({"type": "ok", "cmd": cmd})
        try:
            if cmd == "MOVE" and len(parts) == 4:
                steps, hz = int(parts[2]), float(parts[3])
                d = -1 if steps < 0 else 1
                if a["home_dir"] and d == a["home_dir"] and self._axis_lim(a):
                    return err("already at the limit switch in that direction")
                a.update(dir=d, hz=hz, left=float(abs(steps)), homing=False, last_lim=self._axis_lim(a))
                return self.on_event({"type": "ok", "cmd": cmd})
            if cmd == "HOME" and len(parts) >= 4:
                d, hz = int(parts[2]), float(parts[3])
                budget = float(parts[4]) if len(parts) > 4 else 200000.0
                a.update(dir=d, hz=hz, left=budget, homing=True, home_dir=d, last_lim=self._axis_lim(a))
                return self.on_event({"type": "ok", "cmd": cmd})
        except ValueError:
            pass
        err(f"{cmd}: bad arguments")

    def _step_axes(self, dt: float) -> None:
        for n, a in self._axes.items():
            if not a["dir"]:
                continue
            lim = self._axis_lim(a)
            toward = a["home_dir"] != 0 and a["dir"] == a["home_dir"]
            if lim and (a["homing"] or not a["last_lim"] or toward):
                if a["homing"]:
                    a["offset"] = a["phys"]          # the firmware zeroes the count at the switch
                a["dir"] = 0
                self.on_event({"type": "move", "axis": n, "pos": round(a["phys"] - a["offset"]), "reason": "limit"})
                continue
            a["last_lim"] = lim
            step = min(a["hz"] * dt, a["left"])
            a["phys"] += a["dir"] * step
            a["left"] -= step
            if a["left"] <= 1e-9:
                a["dir"] = 0
                self.on_event({"type": "move", "axis": n, "pos": round(a["phys"] - a["offset"]),
                               "reason": "travel" if a["homing"] else "done"})

    def _machine_fields(self) -> dict:
        """The samples' stepper, limit-switch and encoder fields."""
        with self._lock:
            lim = 0
            for n, a in self._axes.items():
                # The input as read: low at the switch for LIMPOL LOW, high for HIGH.
                if self._axis_lim(a) == a["high"]:
                    lim |= 1 << (n - 1)
            return {"pos1": round(self._axes[1]["phys"] - self._axes[1]["offset"]),
                    "pos2": round(self._axes[2]["phys"] - self._axes[2]["offset"]),
                    "mov": sum(1 << (n - 1) for n, a in self._axes.items() if a["dir"]), "lim": lim,
                    "enc": int(self._enc), "encz": int(abs(self._enc) // self.enc_counts_per_rev)}

    def send(self, command: str) -> None:
        cmd = command.strip().upper()
        parts = cmd.split()
        if not parts:
            return
        if parts[0] in ("MOVE", "HOME", "STOP", "ENA", "LIMPOL"):
            with self._lock:
                self._axis_command(parts[0], parts)
        elif cmd == "ENC ZERO":
            with self._lock:
                self._enc = 0.0
            self.on_event({"type": "ok", "cmd": "ENC"})
        elif cmd == "SCAN":
            self.on_event({"type": "scan", "bus": "main", "addr": [0x25, 0x28, 0x48, 0x49, 0x4B, 0x76], "full": False})
            self.on_event({"type": "scan_done", "mux": 0})
        elif cmd == "INFO":
            self.on_event(self._inventory("info"))
        elif cmd.startswith("RELAY "):
            # Four motor relays like the PCB, with the firmware's replies and hold-off. The
            # simulated vacuum runs while any motor is on.
            parts = cmd.split()
            if len(parts) == 3 and parts[1] in ("1", "2", "3", "4") and parts[2] in ("ON", "OFF"):
                ch, on = int(parts[1]), parts[2] == "ON"
                bit = 1 << (ch - 1)
                self._relays = (self._relays | bit) if on else (self._relays & ~bit)
                self._vac_on, self._relay_at = bool(self._relays), time.monotonic()
                self.on_event({"type": "relay", "ch": ch, "on": on})
            else:
                self.on_event({"type": "error", "cmd": "RELAY", "msg": "RELAY <1..4> ON|OFF"})

    _UNSET = object()
    PEAK_ACFM = 130.0       # a shop vac on a benchtop rig, holding 28" across the test piece
    EXHAUST_RATIO = 0.76    # exhaust ports typically flow 70-80 % of the intake
    PART_Q28 = 105.0        # pressure-drop mode: a turbo manifold flowing 105 CFM at 28"
    RELAY_HOLD_S = 10.0     # like the firmware: a relay drops out this long after its last command
    OFFSETS = {"hsc0": 18.0, "hsc1": -12.0, "sdp": 0.4}   # sensor offsets, so ZERO has work to do
    BARO_PA, T_AMB_C, RH_PCT = 101200.0, 22.0, 42.0

    def hint(self, lift_in: Optional[float] = None, vac_on: Optional[bool] = None,
             plug=_UNSET, direction: Optional[str] = None, mode: Optional[str] = None,
             target_inh2o: Optional[float] = None) -> None:
        if lift_in is not None:
            self._lift_in = lift_in
        if vac_on is not None:
            self._vac_on = vac_on
        if plug is not Simulator._UNSET:
            self._plug = plug
        if direction is not None:
            self._direction = direction
        if mode is not None:
            self._mode = mode
        if target_inh2o is not None:
            self._target_inh2o = target_inh2o

    def _inventory(self, kind: str) -> dict:
        return {"type": kind, "fw": "sim", "board": "simulator", "hz": round(1 / self.period),
                "hsc": True, "sdp": True, "ads": True, "ct": [True, True], "env": "BME280",
                "env_src": "board", "env_board": "BME280", "env_remote": "none", "ds18b20": True,
                "enc": True, "v12": 12.08, "relays": 4, "rly": self._relays, "steppers": 2}

    def run(self) -> None:
        self.on_event({"type": "link", "up": True, "msg": "simulator"})
        self.on_event(self._inventory("boot"))
        seq, t0 = 0, time.monotonic()
        last = t0
        while not self._halt.is_set():
            seq += 1
            now = time.monotonic()
            dt, last = now - last, now
            with self._lock:
                self._step_axes(dt)
                rpm = self._acfm * self.SWIRL_RPM_PER_CFM if self._vac_on else 0.0
                self._enc += rpm / 60.0 * self.enc_counts_per_rev * dt
            if self._relays and time.monotonic() - self._relay_at > self.RELAY_HOLD_S:
                for ch in range(1, 5):
                    if self._relays & (1 << (ch - 1)):
                        self.on_event({"type": "relay", "ch": ch, "on": False, "reason": "timeout"})
                self._relays, self._vac_on = 0, False
            pressure = self._mode == "pressure"
            self.on_sample(self.sample(seq, time.monotonic() - t0, self._lift_in, self._direction,
                                       self._vac_on, self._plug, mode=self._mode,
                                       test_inh2o=self._target_inh2o if pressure else 28.0))
            self._halt.wait(self.period)

    def sample(self, seq: int, t: float, lift_in: float, direction: str = "Intake",
               vac_on: bool = True, plug: Optional[dict] = None, mode: str = "lift",
               test_inh2o: float = 28.0, flow_scale: float = 1.0) -> dict:
        """One raw reading, shaped like the ESP32's, for the bench in the given state.
        mode "pressure" models a pressure-drop test of a part flowing PART_Q28 at 28";
        flow_scale makes it a better or worse part (a ported manifold, a repeat run)."""
        p = self.params
        baro, t_amb, rh = self.BARO_PA, self.T_AMB_C, self.RH_PCT
        pv = ph.vapour_pressure(t_amb, rh)
        rho_amb = ph.air_density_pv(baro, t_amb, pv)
        if vac_on:
            test_pa = test_inh2o * ph.PA_PER_INH2O * (1 + 0.004 * math.sin(t * 0.7)) + self.rng.gauss(0, 12)
            flutter = 1 + 0.015 * math.sin(t * 0.13)          # flow is never quite steady
            if plug:
                plug_mdot = ph.orifice_mass_flow(test_pa, baro, rho_amb,
                                                 float(plug["diameter_in"]) * 0.0254, float(plug["cd"]))
                acfm = plug_mdot / rho_amb * ph.M3S_TO_CFM
            elif mode == "pressure":
                # A fixed restriction: flow goes as the square root of the pressure across it.
                acfm = self.PART_Q28 * flow_scale * math.sqrt(max(test_pa, 0.0) / (28 * ph.PA_PER_INH2O)) * flutter
            else:
                acfm = (self.PEAK_ACFM * (1 - math.exp(-max(lift_in, 0.0) / 0.22)) * flow_scale
                        * math.sqrt(test_inh2o / 28.0) * flutter)
                if direction == "Exhaust":
                    acfm *= self.EXHAUST_RATIO
        else:
            test_pa = self.rng.gauss(0, 3)
            acfm = 0.0
        self._acfm = acfm                       # the swirl meter turns with it

        p1 = baro - test_pa
        rho1 = ph.air_density_pv(p1, t_amb, pv * p1 / baro)
        mdot = max(acfm, 0.0) / ph.M3S_TO_CFM * rho_amb
        dp = ph.venturi_dp_for_mass_flow(mdot, p1, rho1, p.venturi_inlet_d_m,
                                         p.venturi_throat_d_m, p.venturi_c) if mdot > 0 else 0.0
        v_port = (mdot / rho1) / self._port_area_m2
        q = 0.5 * rho1 * v_port ** 2 * 0.85   # a probe off-centre reads below the core
        coeffs = p.maf_coeffs
        maf_v = (self._maf_volts_for(mdot * 3600.0 * self._maf_error(acfm), coeffs)
                 if coeffs else float("nan"))
        off = self.OFFSETS

        return {
            "seq": seq, "ms": int(t * 1000), "_rx": time.monotonic(),
            "hsc0": test_pa + off["hsc0"] + self.rng.gauss(0, 4),
            "hsc1": dp + off["hsc1"] + self.rng.gauss(0, 4),
            # What the SDP810 reports for q: scaled by absolute pressure, clipped at 500 Pa.
            "sdp": min(q * p1 / ph.SDP_CAL_PA, 500.0) + off["sdp"] + self.rng.gauss(0, 0.05),
            "maf_v": maf_v + self.rng.gauss(0, 0.002),
            "v5": 4.78 + self.rng.gauss(0, 0.002),
            "baro": baro, "t_amb": t_amb, "rh": rh, "t_brd": t_amb + 5.0, "t_str": t_amb + 0.3,
            # A running vacuum motor draws ~10 A; a stopped one reads the clamp's noise floor.
            **{f"ct{ch}": (9.6 + acfm / 60 + self._aux_rng.gauss(0, 0.05) if self._relays & (1 << (ch - 1))
                           else abs(self._aux_rng.gauss(0, 0.01))) for ch in range(1, 5)},
            "v12": 12.08 + self._aux_rng.gauss(0, 0.01), "rly": self._relays,
            # The 3.3 V rail, and the MAF thermistor reading about 22 degC through its 10k pull-up.
            "v33": 3.297 + self._aux_rng.gauss(0, 0.002), "iat_v": 0.605 + self._aux_rng.gauss(0, 0.001),
            **self._machine_fields(), "st0": 0, "flags": 0,
        }

    DEMO_TEST = {"customer": "Pro Xe Automotive (demo)", "part_name": "Turbo manifold",
                 "part_number": "PX-1001", "notes": "Simulated data, to show the screens."}
    # (run name, flow vs stock, repeats): Port 1 is a real gain, Port 2 is within the scatter.
    DEMO_RUNS = (("Stock", 1.000, 3), ("Port 1", 1.055, 3), ("Port 2", 1.010, 2))

    def demo_test(self, targets=(5, 10, 15, 20, 28), seconds: float = 3.0, seed: int = 7) -> list:
        """A finished pressure-drop test for --demo: each run a sweep through the target
        pressures, each point a full averaging window of raw samples.
        Returns [{"name", "mode", "points": [(target, direction, samples)]}]."""
        n = max(int(seconds / self.period), 3)
        self.rng.seed(seed)            # the same demo every time
        out = []
        for name, scale, repeats in self.DEMO_RUNS:
            for _ in range(repeats):
                run_scale = scale * self.rng.gauss(1.0, 0.004)    # refitting the part moves it a little
                pts = []
                for target in targets:
                    t0 = self.rng.uniform(0.0, 100.0)
                    pts.append((float(target), "Intake",
                                [self.sample(k, t0 + k * self.period, 0.0, mode="pressure",
                                             test_inh2o=float(target), flow_scale=run_scale)
                                 for k in range(n)]))
                out.append({"name": name, "mode": "pressure", "points": pts})
        return out

    @classmethod
    def _maf_error(cls, acfm: float) -> float:
        """A believable MAF: about 2 % high at low flow, about 1 % low near full flow."""
        return 1 + 0.025 * math.exp(-acfm / 30.0) - 0.01 * acfm / cls.PEAK_ACFM

    @staticmethod
    def _maf_volts_for(kg_h: float, coeffs) -> float:
        """Invert the DIYFB polynomial by bisection (it's monotonic over 1-5 V)."""
        lo, hi = 1.0, 5.0
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if ph.maf_kg_per_h(mid, coeffs, 5.0) < kg_h:
                lo = mid
            else:
                hi = mid
        return 0.5 * (lo + hi) * 4.78 / 5.0   # undo the supply correction the Pi will apply
