# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Sound cards that QEMU does not have, behind its usb-redir device.

This is the device's end of the usbredir protocol, as far as a full-speed
sound card needs it. The card answers control requests itself, and keeps what
it is sent.
"""
import random
import socket
import struct
import threading
import time

# usbredir packet types
HELLO, CONNECT, DISCONNECT, INTERFACES, ENDPOINTS = 0, 1, 2, 4, 5
SET_CONFIG, CONFIG_STATUS, SET_ALT, ALT_STATUS = 6, 8, 9, 11
START_ISO, STOP_ISO, ISO_STATUS, CONTROL, ISO = 12, 13, 14, 100, 102
OK, IOERROR, STALL = 0, 3, 4
ISOCHRONOUS, INVALID = 1, 255
# device version, packet sizes, long IDs, long bulk transfers: xHCI needs them
CAPABILITIES = 1 << 1 | 1 << 4 | 1 << 5 | 1 << 6

ENDPOINT = 2
LOWEST, HIGHEST, STEP = -12800, 0, 256     # volume, 1/256 dB


def rates(*hz):
    return b"".join(struct.pack("<I", r)[:3] for r in hz)


def desc(kind, *data):
    body = b"".join(bytes([d]) if isinstance(d, int) else d for d in data)
    return bytes([len(body) + 2, kind]) + body


def interface(number, alt, endpoints, subclass):
    return desc(4, number, alt, endpoints, 1, subclass, 0, 0)


def streaming(alt, channels, sample, bits, count, hz, packet, attributes=0x0D, controls=1):
    """An alternate setting of interface 2 with one endpoint, synchronous
    unless attributes says otherwise."""
    return [interface(2, alt, 1, 2),
            desc(0x24, 1, 1, 3, b"\x01\x00"),
            desc(0x24, 2, 1, channels, sample, bits, count, hz),
            desc(5, ENDPOINT, attributes, struct.pack("<H", packet), 1, 0, 0),
            desc(0x25, 1, controls, 0, b"\x00\x00")]


def function():
    """The descriptors behind the configuration's own.

    terminal 1 -> feature unit 2 (mute for each channel) -> selector 3 ->
    feature unit 4 (one volume for all) -> terminal 5, headphones. Interface 1
    is there to be skipped: it only records.
    """
    units = [desc(0x24, 2, 1, b"\x01\x01", 0, 2, b"\x03\x00", 0, 0),
             desc(0x24, 6, 2, 1, 1, 0, 1, 1, 0),
             desc(0x24, 5, 3, 2, 9, 2, 0),
             desc(0x24, 6, 4, 3, 1, 2, 0, 0, 0),
             desc(0x24, 3, 5, b"\x02\x03", 0, 4, 0)]
    header = desc(0x24, 1, b"\x00\x01", struct.pack("<H", 10 + sum(map(len, units))), 2, 1, 2)
    return [interface(0, 0, 0, 1), header, *units,
            interface(1, 0, 0, 2), interface(1, 1, 1, 2),
            desc(0x24, 1, 7, 1, b"\x01\x00"),
            desc(0x24, 2, 1, 1, 2, 16, 1, rates(48000)),
            desc(5, 0x81, 0x0D, struct.pack("<H", 96), 1, 0, 0),
            desc(0x25, 1, 0, 0, b"\x00\x00"),
            interface(2, 0, 0, 2),
            *streaming(1, 2, 3, 24, 2, rates(44100, 48000), 288),
            # asynchronous: nobody would listen to its feedback
            *streaming(2, 1, 2, 16, 1, rates(48000), 96, attributes=0x05),
            *streaming(3, 2, 2, 16, 0, rates(8000, 48000), 192),
            *streaming(4, 8, 2, 16, 1, rates(48000), 768)]


def broken(seed):
    """The same with a few wrong bytes in the class and endpoint descriptors."""
    rnd = random.Random(seed)
    parts = [bytearray(p) for p in function()]
    for _ in range(rnd.randint(1, 4)):
        part = rnd.choice([p for p in parts if p[1] != 4])
        # lengths and counts are the interesting ones
        at = rnd.choice([0, *range(2, len(part)), len(part) - 1])
        part[at] = rnd.choice([0, 1, 2, part[at] ^ 1, 0x7F, 0x80, 0xFF, rnd.randrange(256)])
    return [bytes(p) for p in parts]


class Card:
    def __init__(self, sock, descriptors, volume=True, strict=True):
        self.sock, self.volume_works, self.strict = sock, volume, strict
        body = b"".join(descriptors)
        self.config = desc(2, struct.pack("<H", 9 + len(body)), 3, 1, 0, 0x80, 50) + body
        self.device = desc(1, b"\x10\x01", 0, 0, 0, 64, b"\x09\x12\x01\x00\x00\x01", 0, 0, 0, 1)
        self.configured = self.open = False
        self.alt = 0
        self.volume, self.mutes = -2560, {1: 0, 2: 0}
        self.rate = None
        self.streams = []           # [alternate setting, sampling rate, packets]
        self.lose = None            # the number of a packet to report as lost
        self.bad = []               # what a driver must not do

    # ---- to QEMU ----

    def send(self, kind, ident, body):
        """The ID has 64 bits once both ends have said hello."""
        head = struct.pack("<III" if kind == HELLO else "<IIQ", kind, len(body), ident)
        self.sock.sendall(head + body)

    def plug(self):
        self.open = True
        self.sock.settimeout(None)
        threading.Thread(target=self._serve, daemon=True).start()
        self.send(HELLO, 0, b"udi-x sound card".ljust(64, b"\0") + struct.pack("<I", CAPABILITIES))
        self.send(INTERFACES, 0, struct.pack("<I", 3) + b"".join(
            bytes(row).ljust(32, b"\0") for row in ((0, 1, 2), (1, 1, 1), (1, 2, 2), (0, 0, 0))))
        kinds, sizes = [INVALID] * 32, [0] * 32
        kinds[0] = kinds[16] = 0
        sizes[0] = sizes[16] = 64
        kinds[ENDPOINT], sizes[ENDPOINT] = ISOCHRONOUS, 768
        self.send(ENDPOINTS, 0, bytes(kinds) + bytes([1] * 32) + bytes(32)[:ENDPOINT] + b"\x02" +
                  bytes(29) + struct.pack("<32H", *sizes))
        self.send(CONNECT, 0, struct.pack("<BBBBHHH", 1, 0, 0, 0, 0x1209, 1, 0x0100))

    def unplug(self):
        self.send(DISCONNECT, 0, b"")
        self.open = False
        self.sock.shutdown(socket.SHUT_RDWR)    # close() waits for the reader
        self.sock.close()

    # ---- from QEMU ----

    def _read(self, size):
        data = b""
        while len(data) < size:
            more = self.sock.recv(size - len(data))
            if not more:
                raise OSError("closed")
            data += more
        return data

    def _serve(self):
        try:
            while True:
                kind, size, ident = struct.unpack("<III", self._read(12))
                if kind != HELLO:
                    ident |= int.from_bytes(self._read(4), "little") << 32
                self._packet(kind, ident, self._read(size))
        except OSError as error:
            if self.open:
                self.bad.append(f"connection: {error}")
        except Exception as error:  # report it instead of a guest that waits
            self.bad.append(f"{type(error).__name__}: {error}")

    def _packet(self, kind, ident, body):
        if kind == SET_CONFIG:
            self.send(CONFIG_STATUS, ident, bytes([OK, body[0]]))
            self.configured = True
        elif kind == SET_ALT:
            number, alt = body
            if number == 2:
                self.alt = alt
                if alt:
                    self.rate = None
                    self.streams.append([alt, None, []])
            self.send(ALT_STATUS, ident, bytes([OK, number, alt]))
        elif kind == ISO:
            endpoint, _, length = struct.unpack("<BBH", body[:4])
            if endpoint != ENDPOINT or not self.alt or length != len(body) - 4:
                self.bad.append(f"packet of {length} bytes, alternate setting {self.alt}")
                return
            packets = self.streams[-1][2]
            packets.append(body[4:])
            if len(packets) == self.lose:
                self.lose = None
                self.send(ISO_STATUS, 0, bytes([IOERROR, ENDPOINT]))
        elif kind == CONTROL:
            endpoint, request, to, _, value, index, length = struct.unpack("<BBBBHHH", body[:10])
            answer = self._control(to, request, value, index, length, body[10:])
            status = STALL if answer is None else OK
            answer = (answer or b"")[:length]
            self.send(CONTROL, ident, struct.pack(
                "<BBBBHHH", endpoint, request, to, status, value, index,
                len(answer) if to & 0x80 else length) + answer)

    def _control(self, to, request, value, index, length, data):
        """The answer to a control request, or None for a stall."""
        if to == 0x80 and request == 6:
            return {0x100: self.device, 0x200: self.config}.get(value)
        control, channel = value >> 8, value & 0xFF
        if to & 0x7F == 0x21 and index == 0x0400 and control == 2 and channel == 0 and length == 2:
            if not self.volume_works:
                return None
            if request == 1:
                self.volume, = struct.unpack("<h", data)
                return b""
            got = {0x81: self.volume, 0x82: LOWEST, 0x83: HIGHEST, 0x84: STEP}.get(request)
            return None if got is None else struct.pack("<h", got)
        if to & 0x7F == 0x21 and index == 0x0200 and control == 1 and channel in (1, 2) and length == 1:
            if request == 1:
                self.mutes[channel] = data[0]
                return b""
            return bytes([self.mutes[channel]]) if request == 0x81 else None
        if to == 0x22 and request == 1 and value == 0x0100 and index == ENDPOINT and length == 3:
            self.rate = int.from_bytes(data, "little")
            if self.rate == 22050 or not self.streams:
                return None         # not with this card
            self.streams[-1][1] = self.rate
            return b""
        if to & 0x60 == 0x20:
            self.bad.append(f"request {to:02x} {request:02x} {value:04x} {index:04x} {length}")
        return None

    def wait(self, ready, what):
        end = time.monotonic() + 20
        while not ready():
            if (self.strict and self.bad) or time.monotonic() > end:
                raise RuntimeError(f"card: {'; '.join(self.bad) or what}")
            time.sleep(0.005)
