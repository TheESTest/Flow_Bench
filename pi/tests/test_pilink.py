"""The I2C backup link: frame protocol, recovery from bad frames, and EspLink's merging of two links."""

import json
import random
import sys
import time
import types

from flowbench import pilink
from flowbench.link import EspLink, SerialTransport
from flowbench.pilink import (CMD_MAX, FRAME_DATA, FRAME_LEN, MSG_COMMAND, MSG_REWIND, FrameStream, I2cTransport,
                              command_message, crc8, crc16, make_frame, rewind_message)


class FakeEsp:
    """The firmware's side of the protocol (firmware/src/pilink.cpp), in Python."""

    RING = 8192

    def __init__(self, boot: int = 0x1234):
        self.ring = bytearray(self.RING)
        self.head = self.tail = self.send_pos = 0
        self.boot = boot
        self.commands = []
        self.rewinds = 0
        self.fifo = b""
        self._load()

    def output(self, data: bytes) -> None:            # pilink::write
        new_head = self.head + len(data)
        if new_head - self.tail > self.RING:
            self.tail = new_head - self.RING
        for i, b in enumerate(data):
            self.ring[(self.head + i) % self.RING] = b
        self.head = new_head

    def _load(self) -> None:                           # loadFrame()
        self.send_pos = max(self.send_pos, self.tail)
        avail = self.head - self.send_pos
        n = min(avail, FRAME_DATA)
        data = bytes(self.ring[(self.send_pos + i) % self.RING] for i in range(n))
        self.fifo = make_frame(self.boot, self.send_pos & 0xFFFF, data, more=avail > n)
        self.send_pos += n

    def read(self) -> bytes:                           # the Pi reads; at the STOP the next frame loads
        frame = self.fifo
        self._load()
        return frame

    def write(self, msg: bytes) -> None:               # handleWrite()
        if len(msg) < 2 or crc8(msg[:-1]) != msg[-1]:
            return
        if msg[0] == MSG_COMMAND and len(msg) == msg[1] + 3:
            self.commands.append(msg[2:2 + msg[1]].decode())
        elif msg[0] == MSG_REWIND and len(msg) == 4:
            off = msg[1] | msg[2] << 8
            pos = self.head - ((self.head - off) & 0xFFFF)
            self.send_pos = max(pos, self.tail)
            self.rewinds += 1
            self._load()


def pump(esp: FakeEsp, stream: FrameStream, reads: int, corrupt=None) -> list:
    """The Pi's polling loop, as I2cTransport._poll runs it, with optional corruption."""
    lines = []
    for _ in range(reads):
        frame = esp.read()
        if corrupt is not None:
            frame = corrupt(frame)
        fed = stream.feed(frame)
        if fed.rewind is not None:
            esp.write(rewind_message(fed.rewind))
        lines += fed.lines
    return lines


def test_crcs_match_the_published_check_values():
    assert crc16(b"123456789") == 0x29B1          # CRC-16/CCITT-FALSE
    assert crc8(b"\xBE\xEF") == 0x92              # Sensirion's example, same polynomial as the firmware


def test_frames_are_32_bytes_and_carry_24():
    assert len(make_frame(1, 0, b"x" * FRAME_DATA)) == FRAME_LEN == 32
    assert FRAME_DATA == 24


def test_lines_come_through_in_order():
    esp, stream = FakeEsp(), FrameStream()
    sent = [json.dumps({"seq": i, "pad": "x" * (i % 97)}).encode() for i in range(1, 60)]
    for s in sent:
        esp.output(s + b"\n")
    assert pump(esp, stream, 400) == sent
    assert stream.bad == 0 and stream.lost == 0


def test_garbled_frames_are_asked_for_again_and_nothing_is_lost():
    rng = random.Random(3)
    esp, stream = FakeEsp(), FrameStream()

    def corrupt(frame: bytes) -> bytes:
        if rng.random() < 0.15:                    # 15 % of reads damaged in flight
            i = rng.randrange(len(frame))
            return frame[:i] + bytes([frame[i] ^ (1 << rng.randrange(8))]) + frame[i + 1:]
        return frame

    sent, got = [], []
    for k in range(40):                            # data arriving while the Pi reads, as it does
        line = json.dumps({"eid": k, "type": "relay", "msg": "y" * rng.randrange(200)}).encode()
        sent.append(line)
        esp.output(line + b"\n")
        got += pump(esp, stream, rng.randrange(1, 12), corrupt)
    got += pump(esp, stream, 2000, corrupt)
    assert got == sent
    assert stream.bad > 10 and esp.rewinds > 10


def test_a_missed_frame_is_resent():
    esp, stream = FakeEsp(), FrameStream()
    esp.output(b'{"a":1}\n' + b'{"b":2,"pad":"' + b"z" * 60 + b'"}\n')
    lines = pump(esp, stream, 1)
    esp.read()                                     # a read whose frame the Pi never saw
    lines += pump(esp, stream, 10)
    assert lines == [b'{"a":1}', b'{"b":2,"pad":"' + b"z" * 60 + b'"}']
    assert esp.rewinds == 1 and stream.lost == 0


def test_falling_a_buffer_behind_loses_old_lines_but_resyncs_on_whole_lines():
    esp, stream = FakeEsp(), FrameStream()
    esp.output(b'{"first":1}\n')
    assert pump(esp, stream, 2) == [b'{"first":1}']
    old = [json.dumps({"seq": i, "pad": "p" * 100}).encode() for i in range(200)]   # ~24 kB, 3x the buffer
    for line in old:
        esp.output(line + b"\n")
    got = pump(esp, stream, 2000)
    assert got and stream.lost > 0
    assert all(json.loads(g) for g in got)          # every line handed on is a whole line
    assert got == old[-len(got):]                  # the newest ones, in order


def test_a_restarted_esp32_is_followed_from_its_first_line():
    esp, stream = FakeEsp(boot=1), FrameStream()
    esp.output(b'{"before":1}\n')
    assert pump(esp, stream, 2) == [b'{"before":1}']
    esp2 = FakeEsp(boot=2)                         # rebooted: new boot id, stream from 0
    esp2.output(b'{"type":"boot"}\n')
    assert pump(esp2, stream, 2) == [b'{"type":"boot"}']
    assert stream.restarts == 1


def test_joining_mid_line_skips_the_partial_line():
    esp, stream = FakeEsp(), FrameStream()
    esp.output(b'{"partial":"' + b"q" * 40 + b'"}\n{"whole":1}\n')
    esp.read()                                     # the frame loaded before the data was written: empty
    esp.read()                                     # someone else read the first frame of data
    assert pump(esp, stream, 6) == [b'{"whole":1}']


def test_commands_and_their_limits():
    esp = FakeEsp()
    esp.write(command_message("relay 1 on"))
    assert esp.commands == ["relay 1 on"]
    try:
        command_message("x" * (CMD_MAX + 1))
        assert False, "too long a command should be refused"
    except ValueError:
        pass
    bad = bytearray(command_message("PING"))
    bad[3] ^= 0x01
    esp.write(bytes(bad))
    assert esp.commands == ["relay 1 on"]          # a damaged write is dropped, not misread


# ------------------------------------------------------------------ EspLink: two links, one stream

def make_link():
    samples, events = [], []
    link = EspLink("auto", 921600, samples.append, events.append, links=())
    return link, samples, events


def test_each_line_is_kept_once_whichever_link_brings_it_first():
    link, samples, events = make_link()
    s = b'{"seq":7,"ms":140,"hsc0":1.0}'
    e = b'{"type":"relay","ch":1,"on":true,"eid":12}'
    link._on_line("usb", s)
    link._on_line("i2c", s)
    link._on_line("i2c", e)                        # this time the backup link was first
    link._on_line("usb", e)
    assert [x["seq"] for x in samples] == [7] and samples[0]["_via"] == "usb"
    assert len(events) == 1 and events[0]["_via"] == "i2c"


def test_repeated_events_with_new_ids_all_get_through():
    link, _samples, events = make_link()
    for eid in (1, 2, 3):                          # the same reply to three RELAY refreshes
        link._on_line("usb", b'{"type":"relay","ch":1,"on":true,"eid":%d}' % eid)
    assert len(events) == 3


def test_lines_without_ids_are_never_dropped():
    """Firmware before 2.1 sends no "eid": identical replies must all still arrive."""
    link, _samples, events = make_link()
    for _ in range(3):
        link._on_line("usb", b'{"type":"pong","fw":"2.0.1"}')
    assert len(events) == 3


def test_drops_are_counted_on_usb_only():
    link, samples, _events = make_link()
    for seq in (1, 2, 5):
        link._on_line("usb", b'{"seq":%d}' % seq)
    for seq in (10, 15):                           # I2C carries every fifth sample by design
        link._on_line("i2c", b'{"seq":%d}' % seq)
    assert [s.get("_dropped") for s in samples] == [None, None, 2, None, None]


class FakeTransport:
    def __init__(self, ok=True):
        self.sent, self.ok = [], ok

    def send(self, command):
        self.sent.append(command)
        return self.ok


def test_commands_go_over_usb_while_it_delivers_then_over_i2c():
    link, _samples, _events = make_link()
    usb, i2c = FakeTransport(), FakeTransport()
    link.serial, link.i2c = usb, i2c
    link._on_state("usb", True, "/dev/ttyUSB0")
    link._on_state("i2c", True, "/dev/i2c-1")
    link._on_line("usb", b'{"seq":1}')
    link._on_line("i2c", b'{"seq":1}')
    link.send("RELAY 1 ON")
    assert usb.sent == ["RELAY 1 ON"] and i2c.sent == []
    link._on_state("usb", False, "unplugged")
    link.send("RELAY 1 ON")
    assert i2c.sent == ["RELAY 1 ON"] and len(usb.sent) == 1


def test_replies_to_stray_bytes_are_not_shown_but_real_errors_are():
    """Bench, 17 Nov: after a USB reconnect the ESP32 saw "^]8PING" and "#BPING"."""
    link, _samples, events = make_link()
    for cmd in ("^]8", "#B", "", "8"):
        link._on_line("usb", json.dumps({"type": "error", "cmd": cmd, "msg": "unknown command", "eid": 1}).encode())
    assert events == []
    link._on_line("usb", b'{"type":"error","cmd":"RELAY","ch":1,"msg":"12 V supply is off: the relays need it","eid":2}')
    assert [e["cmd"] for e in events] == ["RELAY"]


def test_a_usb_connection_starts_with_a_bare_newline(monkeypatch):
    """Stray bytes from the CP2102N as it reconnects must not glue onto the first command."""
    written = []

    class FakeSerial:
        in_waiting = 0

        def open(self):
            pass

        def write(self, data):
            written.append(data)

        def read(self, _n):
            time.sleep(0.01)
            return b""

        def close(self):
            pass

    fake = types.ModuleType("serial")
    fake.Serial = FakeSerial
    monkeypatch.setitem(sys.modules, "serial", fake)
    t = SerialTransport("/dev/ttyUSB0", 921600, lambda _line: None, lambda _up, _msg: None)
    t.start()
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and len(written) < 2:
        time.sleep(0.01)
    t.stop()
    t.join(5)
    assert written[:2] == [b"\n", b"INFO\n"]


def test_link_events_say_which_links_are_up():
    link, _samples, events = make_link()
    link._on_state("usb", True, "/dev/ttyUSB0")
    link._on_state("i2c", True, "/dev/i2c-1")
    link._on_state("usb", False, "gone")
    assert [e["via"] for e in events] == ["usb", "usb+i2c", "i2c"]
    assert all(e["up"] for e in events)


# ------------------------------------------------------------------ the Pi wired to the sensor bus

class FakeBus:
    """/dev/i2c-1 as I2cDevice sees it: which addresses answer, and a log of every transaction."""

    def __init__(self, answering):
        self.answering = set(answering)
        self.log = []

    def device(self, _bus, address):
        bus = self

        class Dev:
            def read_frame(self):
                bus.log.append(("frame", address))
                if address not in bus.answering:
                    raise OSError(121, "Remote I/O error")
                return b"\xff" * FRAME_LEN

            def ping(self):
                bus.log.append(("ping", address))
                return address in bus.answering

            def close(self):
                pass

        return Dev()


SENSOR_BUS = {0x25, 0x28, 0x48, 0x49, 0x4B, 0x76}     # what answered the Pi on the bench, 17 Nov 2026


def fake_bus(monkeypatch, answering) -> FakeBus:
    bus = FakeBus(answering)
    monkeypatch.setattr(pilink, "I2cDevice", bus.device)
    monkeypatch.setattr(pilink, "bus_candidates", lambda _setting: [1])
    return bus


def test_a_pi_wired_to_the_sensor_bus_stays_off_it(monkeypatch):
    """Bench, 17 Nov: the Pi polling that bus made most of the ESP32's sensor reads fail."""
    bus = fake_bus(monkeypatch, SENSOR_BUS)
    t = I2cTransport(lambda _line: None, lambda _up, _msg: None)
    assert t._open() is None and t.miswired == {1}
    # Two one-byte reads, and no 32-byte frame read: every Pi read there can collide with the
    # ESP32's and garble a sensor reading (one garbled BME280 read once froze the app, 19 Nov).
    assert bus.log == [("ping", 0x49), ("ping", 0x4B)]
    assert t._open() is None and len(bus.log) == 2          # and never touches it again


def test_an_empty_bus_is_not_taken_for_the_sensor_bus(monkeypatch):
    bus = fake_bus(monkeypatch, set())                       # backup link not wired at all
    t = I2cTransport(lambda _line: None, lambda _up, _msg: None)
    assert t._open() is None and t.miswired == set()
    assert bus.log == [("ping", 0x49), ("frame", 0x42)]      # keeps looking, every 3 s


def test_the_operator_is_told_where_the_wires_go(monkeypatch):
    fake_bus(monkeypatch, SENSOR_BUS)
    link, _samples, events = make_link()
    link.i2c = I2cTransport(lambda raw: link._on_line("i2c", raw), lambda up, msg: link._on_state("i2c", up, msg))
    link._on_state("usb", True, "/dev/ttyUSB0")
    link.i2c.start()
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and not any(e.get("link") == "i2c" for e in events):
        time.sleep(0.01)
    link.i2c.stop()
    link.i2c.join(5)
    e = next(e for e in events if e.get("link") == "i2c")
    assert e["fault"] == "sensor_bus" and "TP13" in e["msg"] and "TP14" in e["msg"]
    assert e["up"] and e["via"] == "usb"                     # USB carries on regardless
