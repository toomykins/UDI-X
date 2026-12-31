# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The smart card in QEMU's reader, or what checks QEMU's emulated one.

The card speaks to ccid-card-passthru in the VSCard protocol of libcacard: three
big-endian words (type, reader, length) and the data. It serves the test's
commands by itself, in a thread. The guest leads the rest: every "HOST:" line is
a method of Test with its arguments.

At the end the USB packets that QEMU recorded are checked against the CCID
specification.
"""

import os
import struct
import subprocess
import threading
import time

READ, WRITE, INFO = 1, 2, 3  # seeds, as in test.c
BAD_BYTE = 1000

INIT, ERROR, READER_ADD, READER_REMOVE, ATR, CARD_REMOVE, APDU = range(1, 8)
NO_READER = 0xFFFFFFFF
AID = b"\xF0UDI-X"

# T=0 with 15 historical bytes, and T=1 (in TD1) with a check byte
ATRS = [bytes([0x3B, 0x0F]) + b"UDI-X test card",
        bytes([0x3B, 0x87, 0x01]) + b"\x01 other" + b"\x5A"]


class Card:
    def __init__(self, guest, name):
        self.guest = guest
        self.sock = guest.connect(name)
        self.sock.settimeout(None)
        self.acks, self.commands = [], []
        self.written = bytearray()
        self.held = []
        self.fault = None
        threading.Thread(target=self._serve, daemon=True).start()
        # magic (in the order of the machine), protocol version, capabilities
        self.send(INIT, b"VSCD" + struct.pack(">II", 2, 0), NO_READER)
        self.acked(READER_ADD, b"test\0", NO_READER)

    def send(self, kind, data=b"", reader=0):
        self.sock.sendall(struct.pack(">III", kind, reader, len(data)) + data)

    def _take(self, count):
        data = b""
        while len(data) < count:
            got = self.sock.recv(count - len(data))
            if not got:
                raise EOFError
            data += got
        return data

    def _serve(self):
        try:
            while True:
                kind, _, size = struct.unpack(">III", self._take(12))
                data = self._take(size)
                if kind == APDU:
                    self.commands.append(data)
                    self._command(data)
                elif kind == ERROR:
                    self.acks.append(struct.unpack(">I", data)[0])
        except (EOFError, OSError):
            pass
        except Exception as exc:  # shown by the next check()
            self.fault = exc

    def answer_late(self):
        while self.held:
            self.send(APDU, self.held.pop(0))

    def check(self):
        if self.fault:
            raise self.fault

    def acked(self, kind, data=b"", reader=0):
        """Send a message that QEMU confirms."""
        count = len(self.acks)
        self.send(kind, data, reader)
        end = time.monotonic() + 10
        while len(self.acks) == count:
            if time.monotonic() > end:
                raise RuntimeError(f"no answer to message {kind}")
            time.sleep(0.002)
        self.guest.require(self.acks[-1] == 0, f"message {kind}: error {self.acks[-1]}")

    def _command(self, data):
        self.answer_late()
        cla, ins, p1, p2 = data[:4]
        at = p1 << 8 | p2
        p3 = data[4] if len(data) > 4 else 0
        body = data[5:]
        ok = b"\x90\0"
        if (cla, ins) == (0, 0xB0) and at == 0x9000 and p3 != 8:
            answer = b"\x6C\x08"
        elif (cla, ins) == (0, 0xB0):
            answer = bytearray(self.guest.pattern(READ, at, p3 or 256))
            if self.guest.variant == "badbyte" and at <= BAD_BYTE < at + len(answer):
                answer[BAD_BYTE - at] ^= 0x10
            answer += ok
        elif (cla, ins) == (0, 0xD6):
            good = at == len(self.written) and len(body) == p3
            self.written += body
            answer = ok if good else b"\x67\0"
        elif (cla, ins) == (0, 0xA4):
            answer = b"\x61\x10" if (p1, p2, p3, body) == (4, 0, len(AID), AID) else b"\x6A\x82"
        elif (cla, ins) == (0, 0xC0):
            answer = self.guest.pattern(INFO, 0, p3) + ok
        elif cla == 0x80 and ins == 0x10:
            answer = bytes(at)
        elif cla == 0x80 and ins == 0x20:
            self.send(ERROR, struct.pack(">I", 1))
            return
        elif cla == 0x80 and ins == 0x30:
            answer = b""
        elif cla == 0x80 and ins == 0x40:
            time.sleep(at / 1000)
            answer = ok
        elif cla == 0x80 and ins == 0x50:
            # as many bytes as the next read asks for, which must not get them
            self.held.append(b"\xEE" * 200 + ok)
            return
        elif cla == 0x80 and ins == 0x60:
            answer = ok
        else:
            answer = b"\x6D\0"
        self.send(APDU, bytes(answer))


class Test:
    def __init__(self, guest):
        self.guest = guest
        self.card = Card(guest, "card")
        self.atr_now = None
        self.seen = 0
        self.reader = "reader"

    def new_commands(self):
        got = self.card.commands[self.seen:]
        self.seen += len(got)
        return got

    # ---- the guest's requests ----

    def insert(self, which):
        self.atr_now = ATRS[int(which)]
        self.card.acked(ATR, self.atr_now)

    def remove(self):
        self.card.held.clear()
        self.card.acked(CARD_REMOVE)

    def atr(self, _, text):
        self.guest.require(bytes.fromhex(text) == self.atr_now,
                           f"ATR {text}, expected {self.atr_now.hex()}")

    def written(self, count):
        want = self.guest.pattern(WRITE, 0, int(count))
        self.guest.require(self.card.written == want, "the written data differs")
        self.guest.passed(f"the card has got the guest's {count} bytes")
        self.new_commands()

    def short(self):
        got = self.new_commands()[-1]
        self.guest.require(got == b"\x80\x60\xBE\xEF", f"command {got.hex()}")

    def refused(self):
        got = self.new_commands()
        self.guest.require(not got, f"refused requests sent {[c.hex() for c in got]}")

    def queued(self, count):
        got = [c[2] << 8 | c[3] for c in self.new_commands() if c[:2] == b"\x80\x40"]
        self.guest.require(got == [1500, *range(1, int(count))], f"commands {got}")

    def late(self, delay=0):
        time.sleep(int(delay) / 1000)
        self.card.answer_late()

    def unplug(self):
        self.guest.command("device_del", id=self.reader)
        self.guest.event("DEVICE_DELETED")

    def plug(self):
        self.card.check()
        self.reader = "reader2"
        self.guest.command("device_add", driver="usb-ccid", id=self.reader, bus="usb.0",
                           pcap="usb2.pcap")
        self.guest.command("device_add", driver="ccid-card-passthru", id="card2",
                           bus="reader2.0", chardev="card2")
        self.card = Card(self.guest, "card2")
        self.seen = 0

    def bye(self):
        self.card.check()
        # Three timeouts. A removal makes the model answer the command, but it
        # forgets that at once: only xHCI has fetched the answer by then.
        polled = self.guest.variant in ("uhci", "ohci")
        check_wire(self.guest, "usb.pcap", False, 4 if polled else 3)
        check_wire(self.guest, "usb2.pcap", True, 1)


class Emulated:
    """QEMU's own card. nssdb.py has made its key and certificate."""

    def __init__(self, guest):
        self.guest = guest
        self.nss = guest.run / "nss"
        self.data = {"certificate": b"", "signature": b""}

    def atr(self, _, text):
        """libcacard's: T=0 only, and nothing after the historical bytes."""
        got = bytes.fromhex(text)
        self.guest.require(got[0] == 0x3B and not got[1] & 0x80 and
                           len(got) == 2 + (got[1] >> 4).bit_count() + (got[1] & 15),
                           f"ATR {text}")

    def _more(self, name, at, text):
        self.guest.require(int(at) == len(self.data[name]), f"{name} at {at}")
        self.data[name] += bytes.fromhex(text)
        return len(self.data[name])

    def certificate(self, at, text):
        want = (self.nss / "cert.der").read_bytes()
        have = self._more("certificate", at, text)
        self.guest.require(want.startswith(self.data["certificate"]), "wrong certificate")
        if have == len(want):
            self.guest.passed(f"the guest has read all {have} bytes of the certificate")

    def digest(self):
        """The guest gets the hash of a new message to sign."""
        (self.nss / "message").write_bytes(os.urandom(100))
        return subprocess.run(["openssl", "dgst", "-sha256", "-r", self.nss / "message"],
                              check=True, capture_output=True, text=True).stdout[:64]

    def signature(self, at, text):
        if self._more("signature", at, text) < 256:
            return
        (self.nss / "signature").write_bytes(self.data["signature"])
        with open(self.nss / "public.pem", "wb") as public:
            subprocess.run(["openssl", "x509", "-in", self.nss / "cert.pem", "-noout", "-pubkey"],
                           check=True, stdout=public)
        done = subprocess.run(["openssl", "dgst", "-sha256", "-verify", self.nss / "public.pem",
                               "-signature", self.nss / "signature", self.nss / "message"],
                              capture_output=True, text=True)
        self.guest.require(done.returncode == 0, f"openssl: {done.stdout}{done.stderr}")
        self.guest.passed("openssl verifies the card's signature")

    def closed(self, timeouts):
        self.guest.require((self.nss / "cert.der").read_bytes() == self.data["certificate"],
                           "the certificate is not complete")
        waits = check_wire(self.guest, "usb.pcap", True, int(timeouts))
        # It is QEMU's fault only if the answer was late on the wire.
        late = sum(wait > 2.5 for wait in waits)
        self.guest.require(late >= int(timeouts), f"{timeouts} timeouts, {late} late answers")


# ---- what went over the wire ----

POWER_ON, POWER_OFF, SLOT_STATUS, XFR_BLOCK = 0x62, 0x63, 0x65, 0x6F
KNOWN = {POWER_ON, POWER_OFF, SLOT_STATUS, 0x6C, XFR_BLOCK}


def packets(path):
    """(time, type, transfer type, endpoint, length, setup, data) from a usbmon capture"""
    data = path.read_bytes()
    at = 24
    while at < len(data):
        size = int.from_bytes(data[at + 8:at + 12], "little")
        head = data[at + 16:at + 80]
        length = int.from_bytes(head[32:36], "little")
        when = int.from_bytes(head[16:24], "little") + int.from_bytes(head[24:28], "little") / 1e6
        yield (when, chr(head[8]), head[9], head[10], length, head[40:48],
               data[at + 80:at + 16 + size])
        at += 16 + size


def check_wire(guest, name, switched_off, expected_aborts):
    """Each message has the next number and an exact length. The result is how long
    each answer took, in seconds."""
    out, sent, answers, aborts = [], {}, {}, 0
    message = left = 0
    for when, kind, transfer, endpoint, length, setup, data in packets(guest.run / name):
        if (transfer, kind, setup[:2]) == (2, "S", b"\x21\x01"):    # control
            # with the number that the second half of the abort would have
            guest.require(setup == bytes([0x21, 1, 0, (out[-1][1] + 1) & 0xFF, 0, 0, 0, 0]),
                          f"abort request {setup.hex()} after {out[-1:]}")
            aborts += 1
        if transfer != 3:                                   # bulk
            continue
        if endpoint & 0x80:
            if (kind == "C" and length >= 10 and data[0] in (0x80, 0x81, 0x82) and
                    data[6] in sent):
                answers.setdefault(data[6], when - sent[data[6]])
        elif kind == "S":
            if left == 0:
                message, size, slot, seq = struct.unpack("<BIBB", data[:7])
                guest.require(message in KNOWN and slot == 0, f"message {data[:10].hex()}")
                guest.require(not out or seq == (out[-1][1] + 1) & 0xFF,
                              f"message number {seq} after {out[-1:]}")
                out.append((message, seq))
                answers.pop(seq, None)
                sent[seq] = when
                left = 10 + size
            left -= length
            guest.require(left >= 0, f"message {out[-1]} is too long")
    kinds = [m for m, _ in out]
    guest.require(kinds[0] == SLOT_STATUS and kinds.count(XFR_BLOCK) > 0, f"messages {kinds}")
    if switched_off:
        unanswered = [m for m in out if m[1] not in answers]
        guest.require(kinds[-1] == POWER_OFF and not unanswered,
                      f"last message {kinds[-1]:#x}, unanswered: {unanswered}")
        guest.passed("the driver switched the card off and waited for all answers")
    guest.require(aborts == expected_aborts, f"{aborts} of {expected_aborts} abort requests")
    guest.passed(f"{len(out)} messages on the wire, {aborts} requests to abort")
    return answers.values()


# Seconds for the next request. The boot alone takes 20 on a very busy host.
PATIENCE = 90


def drive(guest):
    test = Emulated(guest) if guest.variant == "emulated" else Test(guest)
    while True:
        if guest.variant == "badbyte" and test.atr_now:
            guest.request("atr .*", PATIENCE)
            guest.answer()
            guest.wait_for(r"FAIL: uccid: byte .*", PATIENCE)
            return
        name, *args = guest.request(r"(.*)", PATIENCE)[1].split()
        guest.answer(getattr(test, name)(*args) or "")
        if name in ("bye", "closed"):
            return
