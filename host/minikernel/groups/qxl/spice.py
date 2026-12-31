# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""A small SPICE client: what a remote user of the adapter would see.

It opens the main channel, to announce the size of the user's window, and the
display channel, to draw what the server sends. It understands uncompressed
bitmaps and solid fills only, so the server must run with image-compression=off
and streaming-video=off. The Unix socket needs no password, but the protocol
wants an encrypted one anyway. Layouts: SPICE protocol 2.2, little-endian.
"""

import hashlib
import os
import socket
import struct
import threading

MAIN, DISPLAY = 1, 2                                # channels
SET_ACK, PING, DISCONNECTING, NOTIFY = 3, 4, 6, 7   # messages of the server
MAIN_INIT = 103
DRAW_FILL, DRAW_COPY, SURFACE_CREATE, SURFACE_DESTROY = 302, 304, 314, 315
ACK_SYNC, ACK, PONG = 1, 2, 3                       # messages of the client
ATTACH_CHANNELS, AGENT_START, AGENT_DATA = 104, 106, 107
DISPLAY_INIT = 101
AGENT_MONITORS_CONFIG = 2
OAEP_SIZE = 128                                     # of the server's RSA key


def der(data, at):
    """The value of the DER element at `at`, and the place after it."""
    size, at = data[at + 1], at + 2
    if size & 0x80:
        count = size & 0x7F
        size, at = int.from_bytes(data[at:at + count], "big"), at + count
    return data[at:at + size], at + size


def encrypt(key, message):
    """RSA with OAEP and SHA-1, for a key as an X.509 SubjectPublicKeyInfo."""
    info, _ = der(key, 0)
    _, after = der(info, 0)
    bits, _ = der(info, after)
    pair, _ = der(bits[1:], 0)
    modulus, after = der(pair, 0)
    exponent, _ = der(pair, after)

    def mask(seed, size):
        blocks = (hashlib.sha1(seed + struct.pack(">I", i)).digest() for i in range(size // 20 + 1))
        return b"".join(blocks)[:size]

    def xor(a, b):
        return bytes(x ^ y for x, y in zip(a, b))

    padding = bytes(OAEP_SIZE - len(message) - 42)
    block = hashlib.sha1().digest() + padding + b"\1" + message
    seed = os.urandom(20)
    block = xor(block, mask(seed, len(block)))
    seed = xor(seed, mask(block, 20))
    number = pow(int.from_bytes(seed + block, "big"), int.from_bytes(exponent, "big"),
                 int.from_bytes(modulus, "big"))
    return number.to_bytes(OAEP_SIZE, "big")


class Channel:
    def __init__(self, path, kind, session=0):
        self.sending = threading.Lock()     # answers and the user's changes
        self.sock = socket.socket(socket.AF_UNIX)
        self.sock.settimeout(60)
        self.sock.connect(path)
        self.serial = self.window = self.unanswered = 0
        self.sock.sendall(struct.pack("<4sIIIIBBIII", b"REDQ", 2, 2, 18, session, kind, 0, 0, 0, 18))
        magic, _, _, size = struct.unpack("<4sIII", self.read(16))
        reply = self.read(size)
        if magic != b"REDQ" or reply[:4] != bytes(4):
            raise RuntimeError(f"SPICE: link refused: {reply[:4].hex()}")
        self.sock.sendall(encrypt(reply[4:166], b"\0"))
        result = self.read(4)
        if result != bytes(4):
            raise RuntimeError(f"SPICE: ticket refused: {result.hex()}")

    def read(self, size):
        data = bytearray()
        while len(data) < size:
            part = self.sock.recv(size - len(data))
            if not part:
                raise RuntimeError("SPICE: the server closed the connection")
            data += part
        return bytes(data)

    def send(self, kind, data):
        with self.sending:
            self.serial += 1
            self.sock.sendall(struct.pack("<QHII", self.serial, kind, len(data), 0) + data)

    def message(self):
        """The next message that is not for the transport: (type, data)."""
        while True:
            _, kind, size, _ = struct.unpack("<QHII", self.read(18))
            data = self.read(size)
            if self.window:
                self.unanswered += 1
                if self.unanswered == self.window:
                    self.unanswered = 0
                    self.send(ACK, b"")
            if kind == SET_ACK:
                generation, self.window = struct.unpack("<II", data)
                self.unanswered = 0
                self.send(ACK_SYNC, struct.pack("<I", generation))
            elif kind == PING:
                self.send(PONG, data[:12])
            else:
                return kind, data


class Client:
    """A user with one window."""

    def __init__(self, path):
        self.error = None
        self.width = self.height = self.copies = 0
        self.screen = bytearray()
        self.lock = threading.Lock()
        self.reading = threading.Event()
        self.reading.set()
        self.main = Channel(path, MAIN)
        kind, data = self.main.message()
        while kind != MAIN_INIT:
            kind, data = self.main.message()
        self.main.send(ATTACH_CHANNELS, b"")
        self.main.send(AGENT_START, struct.pack("<I", 10))
        self.display = Channel(path, DISPLAY, struct.unpack_from("<I", data)[0])
        self.display.send(DISPLAY_INIT, struct.pack("<BqBi", 0, 0, 0, 0))
        for loop in (self.serve_main, self.serve_display):
            threading.Thread(target=self.guard, args=(loop,), daemon=True).start()

    def guard(self, loop):
        try:
            while True:
                loop()
        except Exception as error:      # shown by the test's next comparison
            self.error = self.error or repr(error)

    def resize(self, width, height):
        """The user changes the size of the window."""
        config = struct.pack("<IIIIIii", 1, 0, height, width, 32, 0, 0)
        self.main.send(AGENT_DATA, struct.pack("<IIQI", 1, AGENT_MONITORS_CONFIG, 0,
                                               len(config)) + config)

    def serve_main(self):
        self.main.message()

    def serve_display(self):
        self.reading.wait()
        kind, data = self.display.message()
        with self.lock:
            if kind == SURFACE_CREATE:
                surface, width, height, form, _ = struct.unpack("<5I", data)
                if (surface, form) != (0, 32):
                    raise RuntimeError(f"SPICE: surface {surface}, format {form}")
                self.width, self.height = width, height
                self.screen = bytearray(3 * width * height)
            elif kind == SURFACE_DESTROY:
                self.width = self.height = 0
            elif kind == DRAW_COPY:
                self.copy(data)
            elif kind == DRAW_FILL:
                self.fill(data)
            elif 300 < kind < 314:
                raise RuntimeError(f"SPICE: drawing command {kind}")

    def base(self, data):
        """The start of all drawing commands: the box, its clip and the rest."""
        surface, top, left, bottom, right, clip = struct.unpack_from("<IiiiiB", data)
        if surface != 0 or not (0 <= top < bottom <= self.height and
                                0 <= left < right <= self.width):
            raise RuntimeError(f"SPICE: {left},{top}-{right},{bottom} on surface {surface}")
        clips, at = [(top, left, bottom, right)], 21
        if clip:
            count = struct.unpack_from("<I", data, at)[0]
            clips = [struct.unpack_from("<4i", data, at + 4 + 16 * i) for i in range(count)]
            at += 4 + 16 * count
        return (top, left), clips, at

    def put(self, clips, line):
        for top, left, bottom, right in clips:
            for y in range(top, bottom):
                to = 3 * (y * self.width + left)
                self.screen[to:to + 3 * (right - left)] = line(y, left, right)

    def fill(self, data):
        _, clips, at = self.base(data)
        brush, color, rop = struct.unpack_from("<BIH", data, at)
        if (brush, rop) != (1, 8):
            raise RuntimeError(f"SPICE: fill with brush {brush}, operation {rop:#x}")
        pixel = color.to_bytes(4, "little")[2::-1]
        self.put(clips, lambda y, left, right: pixel * (right - left))

    def copy(self, data):
        (top, left), clips, at = self.base(data)
        image, up, x0, down, right, rop = struct.unpack_from("<I4iH", data, at)
        kind, _, _, _, form, flags, _, _, pitch, _ = struct.unpack_from("<8xBBIIBBIIII", data, image)
        # an uncompressed bitmap of XRGB8888 from top to bottom
        if (kind, form, rop) != (0, 8, 8) or not flags & 4:
            raise RuntimeError(f"SPICE: image {kind}, format {form}, flags {flags}, "
                               f"operation {rop:#x}")
        pixels = image + 36
        if len(data) < pixels + down * pitch or 4 * right > pitch:
            raise RuntimeError("SPICE: image too short")

        def line(y, start, end):
            at = pixels + (y - top + up) * pitch + 4 * (x0 - left)
            row = data[at + 4 * start:at + 4 * end]
            out = bytearray(3 * (end - start))
            out[0::3], out[1::3], out[2::3] = row[2::4], row[1::4], row[0::4]
            return out

        self.put(clips, line)
        self.copies += 1
