# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Be the BMC behind QEMU's ipmi-bmc-extern.

The wire format, from the comments and names in QEMU's hw/ipmi/ipmi_bmc_extern.c
and OpenIPMI's "VM" protocol: a message is an ID, the IPMI bytes and a checksum
that makes the sum 0, then A0. A command is one or two bytes, then A1. These two
and AA are sent as AA and the byte with bit 4 set.
"""

import threading
import time

APP, OEM = 0x06, 0x30
ECHO, SLOW, SILENT, WRONG, ATTN_IRQ, ATTN, ATTN_OFF, SLOWER, HOLD = range(1, 10)
LONG = WRONG + 0x10


class Bmc(threading.Thread):
    """One controller. Problems end up in errors, for drive() to report."""

    def __init__(self, guest, name, enables, refuse=False):
        super().__init__(daemon=True)
        self.guest, self.name = guest, name
        self.enables, self.refuse = enables, refuse
        self.set = []               # every accepted Set BMC Global Enables
        self.echoed, self.errors = 0, []
        self.held = None            # a response for later
        self.holding = threading.Event()
        self.lock = threading.Lock()
        self.sock = guest.connect(name)
        self.sock.settimeout(None)

    def send(self, data, end):
        out = bytearray()
        for byte in data:
            out += bytes([0xAA, byte | 0x10]) if byte in (0xA0, 0xA1, 0xAA) else bytes([byte])
        with self.lock:
            self.sock.sendall(bytes(out) + bytes([end]))

    def command(self, code):
        self.send(bytes([code]), 0xA1)

    def later(self, seconds, action, *args):
        timer = threading.Timer(seconds, action, args)
        timer.daemon = True
        timer.start()

    def respond(self, ident, netfn, cmd, data):
        body = bytes([ident, netfn | 4, cmd]) + data
        self.send(body + bytes([-sum(body) & 0xFF]), 0xA0)

    def run(self):
        try:
            message, escape = bytearray(), False
            while data := self.sock.recv(4096):
                for byte in data:
                    if byte == 0xA0:
                        self.message(bytes(message))
                        message.clear()
                    elif byte == 0xA1:
                        message.clear()     # version, capabilities, reset
                    elif byte == 0xAA:
                        escape = True
                    else:
                        message.append(byte & ~0x10 if escape else byte)
                        escape = False
        except OSError:
            pass                            # QEMU has ended
        except Exception as exc:
            self.errors.append(f"{type(exc).__name__}: {exc}")

    def message(self, data):
        if sum(data) & 0xFF:
            raise ValueError("bad checksum")
        ident, netfn, cmd, body = data[0], data[1], data[2], data[3:-1]
        if netfn >> 2 == APP:
            self.app(ident, netfn, cmd, body)
        elif netfn >> 2 == OEM:
            self.oem(ident, netfn, cmd, body)
        else:
            raise ValueError(f"NetFn {netfn:#x}")

    def app(self, ident, netfn, cmd, body):
        code, data = 0, b""
        if cmd == 0x01:                     # Get Device ID
            data = bytes([0x20, 0, 1, 0, 0x02, 0, 1, 2, 3, 4, 5])
        elif cmd == 0x2F:
            data = bytes([self.enables])
        elif cmd == 0x2E and self.refuse:
            code = 0xCC
        elif cmd == 0x2E:
            self.enables = body[0]
            self.set.append(body[0])
            self.command(0x05 if self.enables & 3 else 0x06)
        else:
            code = 0xC1
        self.respond(ident, netfn, cmd, bytes([code]) + data)

    def oem(self, ident, netfn, cmd, body):
        size = len(body)
        want = body[:1] + self.guest.pattern(size, 1, size - 1)
        if body != want:
            raise ValueError(f"wrong bytes in a request of {size}")
        self.echoed += 1
        good = b"\0" + self.guest.pattern(1000 + size, 0, body[0])
        if cmd == SILENT:
            return
        if cmd == HOLD and not body[0]:
            self.held = ident, netfn, cmd, good
            self.holding.set()
            return
        if cmd in (SLOW, SLOWER):
            self.later(0.3 if cmd == SLOW else 2, self.respond, ident, netfn, cmd, good)
        elif cmd == WRONG:
            self.respond(ident, netfn, cmd ^ 1, b"\0")
        elif cmd == LONG:
            self.respond(ident, netfn, cmd, bytes(278))
        else:
            self.respond(ident, netfn, cmd, good)
        if cmd in (ATTN_IRQ, ATTN):
            self.later(0.2, self.command, 0x02 if cmd == ATTN_IRQ else 0x01)
        elif cmd == ATTN_OFF:
            self.command(0x00)


def drive(guest):
    # The interface comes up before its BMC does.
    ssif = guest.wait_for(r"udi_(ssif|ipmi: kcs|ipmi: bt): the BMC is not ready, code d2")[1] == "ssif"
    polled = guest.variant == "polled"
    bmc = Bmc(guest, "bmc", 0x0C, refuse=polled)
    bmc.start()
    if ssif:
        guest.request("release", timeout=60)
        guest.require(bmc.holding.wait(30), "the request to be held arrived")
        bmc.respond(*bmc.held)
        guest.answer()
    guest.request("finished", timeout=60)
    guest.require(not bmc.errors, f"BMC: {bmc.errors}")
    # Turned on at bind with the other bits kept. It is not restored, as the
    # last request before the unbind is one that the BMC does not answer.
    # SSIF has no interrupts to turn on.
    guest.require(bmc.set == ([] if polled or ssif else [0x0F]), f"enables {bmc.set}")
    guest.passed(f"{bmc.echoed} OEM requests arrived with the expected bytes")
    guest.answer()
