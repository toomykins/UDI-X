# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of the codec's cable: supply what the guest records and check
what it plays.

QEMU's D-Bus audio backend asks for samples when the codec needs them and
delivers those it has played, over socket pairs that nobody else can reach. No
bus daemon and no sound device of the host take part. The few D-Bus messages
needed are put together here (D-Bus specification 0.42).
"""

import array
import json
import os
import socket
import struct
import sys
import threading

NOISE_IN, NOISE_OUT = 5, 6          # the signals' seeds, as in test.c
BAD_FRAME = 20000                   # corrupted for the variant "badinput"
CODEC_FIFO = 8192 // 4              # frames that the model drops when it stops
BLOCK = 480                         # frames in one message of the backend


def noise(seed, frame):
    """The right channel of a frame, never 0. The left one is its number."""
    x = (seed << 16 | frame & 0xFFFF) * 0x9E3779B1 & 0xFFFFFFFF
    x ^= x >> 15
    x = x * 0x85EBCA6B & 0xFFFFFFFF
    x ^= x >> 13
    return x & 0xFFFF | 1


# ---- D-Bus ----------------------------------------------------------------------

CALL, REPLY, ERROR = 1, 2, 3
PATH, INTERFACE, MEMBER, ERROR_NAME, REPLY_SERIAL, SIGNATURE, FDS = 1, 2, 3, 4, 5, 8, 9
FIELD_TYPE = {PATH: "o", INTERFACE: "s", MEMBER: "s", ERROR_NAME: "s",
              REPLY_SERIAL: "u", SIGNATURE: "g", FDS: "u"}


def pad(data, size):
    return data + bytes(-len(data) % size)


def string(text):
    return struct.pack("<I", len(text)) + text.encode() + b"\0"


class Peer:
    """A private D-Bus connection to QEMU, which is the authentication server."""

    def __init__(self, sock, pass_fds=False):
        self.sock, self.serial, self.data = sock, 0, b""
        uid = str(os.getuid()).encode().hex()
        credentials = struct.pack("3i", os.getpid(), os.getuid(), os.getgid())
        sock.sendmsg([b"\0"], [(socket.SOL_SOCKET, socket.SCM_CREDENTIALS, credentials)])
        self._say(f"AUTH EXTERNAL {uid}", b"OK")
        if pass_fds:
            self._say("NEGOTIATE_UNIX_FD", b"AGREE_UNIX_FD")
        sock.sendall(b"BEGIN\r\n")

    def _more(self):
        data = self.sock.recv(65536)
        if not data:
            raise EOFError("QEMU closed the connection")
        self.data += data

    def _say(self, line, want):
        self.sock.sendall(line.encode() + b"\r\n")
        while b"\r\n" not in self.data:
            self._more()
        answer, _, self.data = self.data.partition(b"\r\n")
        if not answer.startswith(want):
            raise RuntimeError(f"{line.split()[0]}: {answer!r}")

    def send(self, kind, fields, body=b"", fd=None):
        head = b""
        for code, value in fields:
            sig = FIELD_TYPE[code]
            head = pad(head, 8) + bytes((code, 1)) + sig.encode() + b"\0"
            if sig == "u":
                head = pad(head, 4) + struct.pack("<I", value)
            elif sig == "g":
                head += bytes((len(value),)) + value.encode() + b"\0"
            else:
                head = pad(head, 4) + string(value)
        self.serial += 1
        start = struct.pack("<cBBBIII", b"l", kind, 0, 1, len(body), self.serial, len(head))
        message = pad(start + head, 8) + body
        if fd is None:
            self.sock.sendall(message)
        else:
            sent = self.sock.sendmsg([message], [(socket.SOL_SOCKET, socket.SCM_RIGHTS,
                                                  struct.pack("i", fd))])
            self.sock.sendall(message[sent:])
        return self.serial

    def receive(self):
        """(kind, flags, serial, fields, body) of the next message."""
        while len(self.data) < 16:
            self._more()
        order, kind, flags, _, body, serial, fields = struct.unpack("<cBBBIII", self.data[:16])
        if order != b"l":
            raise RuntimeError("only little-endian hosts are supported")
        start = 16 + fields + -fields % 8
        while len(self.data) < start + body:
            self._more()
        message, self.data = self.data[:start + body], self.data[start + body:]
        at, found = 16, {}
        while at < 16 + fields:
            at += -at % 8
            code, sig = message[at], chr(message[at + 2])
            at += 4
            if sig == "g":
                size, at = message[at], at + 1
                found[code], at = message[at:at + size].decode(), at + size + 1
                continue
            at += -at % 4
            value, at = struct.unpack_from("<I", message, at)[0], at + 4
            if sig != "u":
                size = value
                value, at = message[at:at + size].decode(), at + size + 1
            found[code] = value
        return kind, flags, serial, found, message[start:]

    def call(self, path, interface, member, signature="", body=b"", fd=None):
        fields = [(PATH, path), (INTERFACE, interface), (MEMBER, member)]
        if signature:
            fields.append((SIGNATURE, signature))
        if fd is not None:
            fields.append((FDS, 1))
        serial = self.send(CALL, fields, body, fd)
        while True:
            kind, _, _, found, body = self.receive()
            if kind in (REPLY, ERROR) and found.get(REPLY_SERIAL) == serial:
                if kind == ERROR:
                    raise RuntimeError(f"{member}: {found.get(ERROR_NAME)}: {body!r}")
                return body


class Voice:
    """One direction of the codec at one sample rate."""

    def __init__(self, bits, signed, floating, rate, channels, big):
        self.format = bits, signed, floating, channels, big
        self.rate = rate
        self.frames = 0
        self.runs = []              # playback: bytes between two enables


class Listener(threading.Thread):
    """Answers QEMU's calls for one direction until QEMU is gone."""

    def __init__(self, sock, corrupt):
        super().__init__(daemon=True)
        self.sock, self.corrupt = sock, corrupt
        self.voices = []            # all of them
        self.current = {}           # by QEMU's ID, which it uses again
        self.volumes = []
        self.next = 0               # number of the next frame to supply
        self.left = 0               # of the current 10 ms, see supply()
        self.error = None

    def run(self):
        try:
            peer = Peer(self.sock)
            while True:
                kind, flags, serial, fields, body = peer.receive()
                if kind != CALL:
                    continue
                answer = self.handle(fields.get(MEMBER), body)
                if flags & 1:
                    continue
                if answer is None:
                    peer.send(ERROR, [(ERROR_NAME, "org.freedesktop.DBus.Error.UnknownMethod"),
                                      (REPLY_SERIAL, serial)])
                    continue
                signature, body = answer
                peer.send(REPLY, [(REPLY_SERIAL, serial)] +
                          ([(SIGNATURE, signature)] if signature else []), body)
        except (EOFError, ConnectionError):
            pass
        except Exception as exc:    # reported by drive()
            self.error = f"{type(exc).__name__}: {exc}"

    def supply(self, size, rate):
        """At most 10 ms of signal. QEMU asks once per 10 ms of guest time, or
        twice when its ring buffer wraps, and for all that it has room for. This
        backend has no clock of its own: with everything it asks for, the codec
        would run fast."""
        count = min(size // 4, self.left or rate // 100)
        self.left = (self.left or rate // 100) - count
        frames = array.array("H")
        for frame in range(self.next, self.next + count):
            frames.append(frame & 0xFFFF)
            frames.append(noise(NOISE_IN, frame) ^ (self.corrupt and frame == BAD_FRAME))
        self.next += count
        return frames.tobytes()

    def handle(self, member, body):
        if member == "GetAll":
            return "a{sv}", bytes(8)
        ident = struct.unpack_from("<Q", body)[0]
        if member == "Init":
            bits, signed, floating, rate, channels, _, _, big = \
                struct.unpack_from("<B3xIIIB3xIII", body, 8)
            self.current[ident] = Voice(bits, signed, floating, rate, channels, big)
            self.voices.append(self.current[ident])
        elif member == "SetEnabled":
            if struct.unpack_from("<I", body, 8)[0]:
                self.current[ident].runs.append(bytearray())
        elif member == "SetVolume":
            mute, size = struct.unpack_from("<II", body, 8)
            self.volumes.append((bool(mute), *body[16:16 + size]))
        elif member == "Write":
            size = struct.unpack_from("<I", body, 8)[0]
            self.current[ident].runs[-1] += body[12:12 + size]
            self.current[ident].frames += size // 4
        elif member == "Read":
            size = struct.unpack_from("<Q", body, 8)[0]
            data = self.supply(size, self.current[ident].rate)
            self.current[ident].frames += len(data) // 4
            return "ay", struct.pack("<I", len(data)) + data
        elif member != "Fini":
            return None
        return "", b""


def monitor_command(sock, name, fd=None, **args):
    message = [json.dumps({"execute": name, "arguments": args}).encode()]
    if fd is None:
        sock.sendmsg(message)
    else:
        sock.sendmsg(message, [(socket.SOL_SOCKET, socket.SCM_RIGHTS, struct.pack("i", fd))])
    with sock.makefile("r") as lines:
        for line in lines:
            reply = json.loads(line)
            if "error" in reply:
                raise RuntimeError(f"{name}: {reply['error']}")
            if "return" in reply:
                return


def listen(guest):
    """Become QEMU's audio peer. File descriptors need a QMP socket."""
    with guest.connect("qmp") as qmp:
        with qmp.makefile("r") as lines:
            lines.readline()
        monitor_command(qmp, "qmp_capabilities")
        near, far = socket.socketpair()
        near.settimeout(20)
        with far:
            monitor_command(qmp, "getfd", far.fileno(), fdname="audio")
            monitor_command(qmp, "add_client", protocol="@dbus-display", fdname="audio")
    peer = Peer(near, pass_fds=True)
    listeners = []
    for direction in ("In", "Out"):
        near, far = socket.socketpair()
        listener = Listener(near, direction == "In" and guest.variant == "badinput")
        listener.start()
        with far:
            peer.call("/org/qemu/Display1/Audio", "org.qemu.Display1.Audio",
                      f"Register{direction}Listener", "h", bytes(4), far.fileno())
        listeners.append(listener)
    return peer, *listeners


# ---- checks ------------------------------------------------------------------------

def signal(run):
    """The runs of consecutive signal frames in one played stretch, as
    (first, count). Every other frame has to be silent."""
    frames = array.array("H", bytes(run))
    out, want = [], None
    for left, right in zip(frames[0::2], frames[1::2]):
        if not left and not right:
            want = None
            continue
        if right != noise(NOISE_OUT, left):
            raise RuntimeError(f"played frame {left:#x}, {right:#x} is not of the signal")
        if left == want:
            out[-1][1] += 1
        else:
            out.append([left, 1])
        want = left + 1
    return [tuple(part) for part in out]


def joined(runs):
    """All stretches of a voice, with what continues across a stop put together."""
    out = []
    for first, count in (part for run in runs for part in signal(run)):
        if out and out[-1][0] + out[-1][1] == first:
            out[-1][1] += count
        else:
            out.append([first, count])
    return [tuple(part) for part in out]


def gains(first):
    """(mute, left, right) as the codec reports them while test.c's controls()
    runs, from the gain after the reset. 74 steps of 1 dB are 0 to 255. A mute
    of one channel is a gain of 0."""
    return [(False, first, first), (False, 127, first), (False, 127, 255), (False, 0, 255),
            (True, 0, 0), (False, 127, 0), (False, 127, 255), (False, 255, 255),
            (False, 255, 0), (False, 255, 255)]


def changes(values):
    return [value for i, value in enumerate(values) if i == 0 or value != values[i - 1]]


def check_playback(guest, voices, paused):
    guest.require([v.rate for v in voices] == [48000], "playback did not run at 48000 Hz only")
    parts = joined(voices[0].runs)
    print("host: played", parts)
    # duplex(): 32 periods less 5 frames, then playback_pause(): 24 periods
    guest.require(len(parts) == 3 and parts[0] == (0, 32 * 1024 - 5),
                  f"duplex playback arrived as {parts}")
    (start, before), (again, after) = parts[1:]
    guest.require(start == 0 and again == (paused + 1) * 1024 and again + after == 24 * 1024,
                  f"playback paused in period {paused} arrived as {parts[1:]}")
    guest.require(0 < again - before <= 1024 + CODEC_FIFO + BLOCK,
                  f"{again - before} frames lost in the pause")


def drive(guest):
    peer, capture, playback = listen(guest)
    guest.request("listeners")
    guest.answer()
    if guest.variant == "badinput":
        guest.wait_for(r"FAIL: hda capture 48000 Hz: frame .*", 100)
        return
    paused = int(guest.wait_for(r"hda: playback paused in period (\d+)", 100)[1])
    guest.wait_for("MK GROUP RESULT.*", 100)
    guest.vm.wait(30)
    for listener, first in (capture, 255), (playback, 186):      # 186: -20 dB
        listener.join(5)
        guest.require(not listener.is_alive() and listener.error is None,
                      f"D-Bus: {listener.error}")
        for voice in listener.voices:
            guest.require(voice.format == (16, 1, 0, 2, 0), f"voice format {voice.format}")
        # Without a mixer the codec has no gain to report.
        want = [] if guest.variant == "nomixer" else changes(gains(first))
        guest.require(changes(listener.volumes) == want, f"codec gains {listener.volumes}")
    guest.require({v.rate for v in capture.voices} == {44100, 48000},
                  "capture did not run at 44100 and 48000 Hz")
    check_playback(guest, playback.voices, paused)
    print(f"host: checked formats, {len(capture.volumes)} + {len(playback.volumes)} gains "
          "and the played signal")
