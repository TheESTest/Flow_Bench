"""The I2C backup link to the ESP32. The protocol is described in firmware/src/pilink.h.

The ESP32 is an I2C slave at 0x42, wired to the Pi's I2C pins: 3 (SDA) and 5 (SCL), which are
/dev/i2c-1 on a Pi 4 and a Pi 5 alike once I2C is on (raspi-config, or dtparam=i2c_arm=on).
Each read returns a 32-byte frame carrying the next piece of the same JSON stream the USB link
carries; commands go the other way as small CRC-checked writes.

The ESP32 never stretches the clock, which matters on a Pi 4: its I2C controller mishandles
clock stretching (the Pi 5's doesn't). So both use the hardware I2C on the same pins.

Only the standard library: /dev/i2c-N with plain read() and write() after the I2C_SLAVE ioctl.
"""

from __future__ import annotations

import os
import threading
from typing import Callable, Optional

I2C_SLAVE = 0x0703                       # linux/i2c-dev.h
FRAME_LEN = 32
FRAME_HEAD = 6
FRAME_DATA = FRAME_LEN - FRAME_HEAD - 2  # 24
MAGIC = 0xA5
MSG_COMMAND = 0x01
MSG_REWIND = 0x02
CMD_MAX = 28
DEFAULT_ADDRESS = 0x42
DEFAULT_BUS = 1                          # the header's pins 3 and 5 on a Pi 4 or a Pi 5
# The board's clamp ADCs (ADS1115 U34 and U35). They live only on the ESP32's own sensor bus, so
# if they answer the Pi, its pins 3 and 5 went to J42 or TP8/TP9 instead of TP13/TP14.
SENSOR_BUS_ADDRESSES = (0x49, 0x4B)

NOT_FOUND = ("no ESP32 on I2C (Pi pins 3 and 5): backup link not wired, or I2C off (raspi-config), "
             "or firmware before 2.1")
ON_SENSOR_BUS = ("I2C backup link off: Pi pins 3 and 5 are wired to the board's sensor bus (J42 or TP8/TP9), "
                 "where the Pi would spoil the sensor readings. Move them to TP13 (SDA) and TP14 (SCL), "
                 "then restart the app")


def _crc16_table() -> list:
    table = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) if c & 0x8000 else (c << 1)
        table.append(c & 0xFFFF)
    return table


_CRC16 = _crc16_table()


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: what each frame from the ESP32 ends with."""
    c = 0xFFFF
    for b in data:
        c = ((c << 8) & 0xFFFF) ^ _CRC16[(c >> 8) ^ b]
    return c


def crc8(data: bytes) -> int:
    """Polynomial 0x31, init 0xFF: what the ESP32 checks on each write."""
    c = 0xFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x31) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def command_message(command: str) -> bytes:
    text = command.strip().encode("ascii", errors="replace")
    if not text or len(text) > CMD_MAX:
        raise ValueError(f"an I2C command is 1 to {CMD_MAX} characters: {command!r}")
    body = bytes([MSG_COMMAND, len(text)]) + text
    return body + bytes([crc8(body)])


def rewind_message(offset: int) -> bytes:
    body = bytes([MSG_REWIND, offset & 0xFF, (offset >> 8) & 0xFF])
    return body + bytes([crc8(body)])


def make_frame(boot: int, offset: int, data: bytes, more: bool = False) -> bytes:
    """A frame as the ESP32 builds it: for the tests."""
    if len(data) > FRAME_DATA:
        raise ValueError("too much data for one frame")
    head = bytes([MAGIC, boot & 0xFF, (boot >> 8) & 0xFF, offset & 0xFF, (offset >> 8) & 0xFF,
                  len(data) | (0x80 if more else 0)])
    body = head + data + bytes(FRAME_DATA - len(data))
    c = crc16(body)
    return body + bytes([c & 0xFF, c >> 8])


class Fed:
    """What one frame gave: lines, whether to ask for a resend (and from where), and whether
    to read again straight away."""
    __slots__ = ("lines", "rewind", "more", "ok")

    def __init__(self, lines=(), rewind: Optional[int] = None, more: bool = False, ok: bool = True):
        self.lines, self.rewind, self.more, self.ok = list(lines), rewind, more, ok


class FrameStream:
    """Rebuilds the ESP32's output stream from frames and splits it into lines.

    Pure logic with no I/O, so the tests run it on any computer.
    """

    MAX_LINE = 8192

    def __init__(self) -> None:
        self.boot: Optional[int] = None
        self.expected: Optional[int] = None   # stream offset (low 16 bits) of the next byte needed
        self.buf = b""
        self.synced = False                   # True once lines are known to start at a line start
        self._asked: Optional[int] = None     # the offset last asked for again, so it's asked once
        self.good = self.bad = self.lost = self.restarts = 0

    def feed(self, frame: bytes) -> Fed:
        if (len(frame) != FRAME_LEN or frame[0] != MAGIC
                or crc16(frame[:-2]) != (frame[-2] | frame[-1] << 8) or (frame[5] & 0x7F) > FRAME_DATA):
            self.bad += 1
            return Fed(rewind=self.expected, ok=False)        # garbled: ask for the same data again
        boot = frame[1] | frame[2] << 8
        off = frame[3] | frame[4] << 8
        n, more = frame[5] & 0x7F, bool(frame[5] & 0x80)
        data = frame[FRAME_HEAD:FRAME_HEAD + n]
        self.good += 1

        if boot != self.boot or self.expected is None:
            # The first frame, or the ESP32 restarted: take the stream from here. A stream that
            # starts at 0 starts with a whole line; anywhere else, the text before the first
            # newline is the end of a line whose start was never seen.
            if self.boot is not None:
                self.restarts += 1
            self.boot, self.expected, self.buf, self._asked = boot, off, b"", None
            self.synced = off == 0

        diff = (off - self.expected) & 0xFFFF
        if diff >= 0x8000:
            diff -= 0x10000
        if diff > 0:
            # Bytes went missing between frames. Ask for them once; if they've been overwritten
            # (the Pi fell a whole buffer behind), accept the loss and carry on from here.
            if self._asked != self.expected:
                self._asked = self.expected
                return Fed(rewind=self.expected)
            self.lost += diff
            self.buf, self.synced, self.expected = b"", False, off
        elif diff < 0:
            data = data[-diff:]                                # the start of it is data already had
        self.expected = (self.expected + len(data)) & 0xFFFF
        if not data:
            return Fed(more=more)
        self._asked = None

        self.buf += data
        *complete, self.buf = self.buf.split(b"\n")
        if complete and not self.synced:
            complete = complete[1:]
            self.synced = True
        if len(self.buf) > self.MAX_LINE:                      # no newline in sight: not a line
            self.buf, self.synced = b"", False
        return Fed(lines=[c for c in complete if c], more=more)


class I2cDevice:
    """/dev/i2c-N, talking to one address."""

    def __init__(self, bus: int, address: int):
        import fcntl   # Linux only: imported here so the rest of this module loads anywhere
        self.path = f"/dev/i2c-{bus}"
        self.fd = os.open(self.path, os.O_RDWR)
        try:
            fcntl.ioctl(self.fd, I2C_SLAVE, address)
        except OSError:
            os.close(self.fd)
            raise

    def read_frame(self) -> bytes:
        return os.read(self.fd, FRAME_LEN)

    def write(self, data: bytes) -> None:
        os.write(self.fd, data)

    def ping(self) -> bool:
        """A one-byte read: does anything answer at this address?"""
        try:
            os.read(self.fd, 1)
            return True
        except OSError:
            return False

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass


def on_sensor_bus(bus: int) -> bool:
    """True if the board's clamp ADCs answer on this bus: the Pi is wired to the ESP32's sensor bus.
    The ESP32 is master there, and measured on the bench, a Pi reading that bus too makes most of
    the ESP32's sensor reads fail. Costs at most two one-byte reads."""
    for address in SENSOR_BUS_ADDRESSES:
        try:
            dev = I2cDevice(bus, address)
        except OSError:
            return False
        try:
            if not dev.ping():
                return False
        finally:
            dev.close()
    return True


def bus_candidates(bus) -> list:
    """bus is a number, or "auto": the header's I2C (1), then an i2c-gpio overlay's usual bus (3)."""
    if bus not in (None, "", "auto"):
        return [int(bus)]
    return [b for b in (1, 3) if os.path.exists(f"/dev/i2c-{b}")]


class I2cTransport(threading.Thread):
    """Polls the ESP32 over I2C on its own thread and hands complete lines to on_line(bytes).
    on_state(up, message) is called when the link comes up or goes down."""

    BAD_LIMIT = 40          # frames in a row that fail their CRC: call the link down and reopen

    def __init__(self, on_line: Callable[[bytes], None], on_state: Callable[[bool, str], None],
                 bus="auto", address: int = DEFAULT_ADDRESS, sample_hz: int = 10, poll_s: float = 0.02):
        super().__init__(daemon=True, name="esp-i2c")
        self.on_line = on_line
        self.on_state = on_state
        self.bus_setting = bus
        self.address = address
        self.sample_hz = max(1, min(20, int(sample_hz)))
        self.poll_s = poll_s
        self.bus: Optional[int] = None
        self.up = False
        self.stream = FrameStream()
        self.miswired: set = set()      # buses found to be the board's sensor bus: never touched again
        self._dev: Optional[I2cDevice] = None
        self._lock = threading.Lock()   # one I2C transaction at a time: reads here, writes from send()
        self._halt = threading.Event()

    def stop(self) -> None:
        self._halt.set()

    def send(self, command: str) -> bool:
        try:
            msg = command_message(command)
        except ValueError:
            return False
        with self._lock:
            if self._dev is None:
                return False
            try:
                self._dev.write(msg)
                return True
            except OSError:
                return False

    def _state(self, up: bool, msg: str) -> None:
        if up != self.up:
            self.up = up
            self.on_state(up, msg)

    def _open(self) -> Optional[I2cDevice]:
        """The first candidate bus where the ESP32 answers with a valid frame."""
        for bus in bus_candidates(self.bus_setting):
            if bus in self.miswired:
                continue
            # The sensor-bus check first: two one-byte reads. On a Pi wired to the ESP32's own sensor
            # bus, every read the Pi makes can collide with the ESP32's and garble a reading, so it
            # gets as few as possible: these two, then nothing ever again.
            if on_sensor_bus(bus):
                self.miswired.add(bus)
                continue
            try:
                dev = I2cDevice(bus, self.address)
            except OSError:
                continue
            try:
                for _ in range(3):
                    if FrameStream().feed(dev.read_frame()).ok:
                        self.bus = bus
                        return dev
            except OSError:
                pass
            dev.close()
        return None

    def run(self) -> None:
        reported = None
        while not self._halt.is_set():
            dev = self._open()
            if dev is None:
                msg = ON_SENSOR_BUS if self.miswired else NOT_FOUND
                if msg != reported:   # say so once, not every few seconds
                    reported = msg
                    self.up = True
                    self._state(False, msg)
                self._halt.wait(3.0)
                continue
            reported = None
            with self._lock:
                self._dev = dev
            self.stream = FrameStream()
            try:
                self._poll(dev)
            except OSError as exc:
                self._state(False, f"I2C /dev/i2c-{self.bus}: {exc.strerror or exc}")
            finally:
                with self._lock:
                    self._dev = None
                dev.close()
            self._halt.wait(1.0)

    def _poll(self, dev: I2cDevice) -> None:
        bad = 0
        boot = None
        while not self._halt.is_set():
            with self._lock:
                frame = dev.read_frame()               # OSError if the ESP32 stops answering
            fed = self.stream.feed(frame)
            if fed.rewind is not None:
                with self._lock:
                    dev.write(rewind_message(fed.rewind))
            if not fed.ok:
                bad += 1
                if bad >= self.BAD_LIMIT:
                    raise OSError(0, "only garbled frames: check the backup link's wiring")
                continue                               # straight back for the resend
            bad = 0
            if not self.up:
                self._state(True, f"I2C /dev/i2c-{self.bus} 0x{self.address:02X}")
            if self.stream.boot != boot:               # connected, or the ESP32 restarted
                boot = self.stream.boot
                self.send(f"RATE {self.sample_hz}")
                self.send("INFO")
            for line in fed.lines:
                self.on_line(line)
            if not (fed.more or fed.rewind is not None):
                self._halt.wait(self.poll_s)
