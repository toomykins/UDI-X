# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of the serial line, and of the braille display's.

The guest leads: every "HOST:" line is a method of Line with its arguments.
Both directions of the line are one stream of guest.pattern() each, so a lost,
repeated or changed byte shows at once.
"""

import re
import threading
import time

TX, RX, _, LATE, FILL, CELLS = 1, 2, 3, 4, 5, 6  # seeds, as in test.c
XON, XOFF = b"\x11", b"\x13"
ESC = b"\x1b"
BAD_BYTE = 1000

# vendor requests as QEMU logs them: bmRequestType << 8 | bRequest
RESET, MODEM_CTRL, FLOW_CTRL, SET_BAUD, SET_DATA = range(0x4000, 0x4005)
MODEM_STAT = 0xC005


class Wire:
    """A socket with threads, because QEMU stands still while it cannot write."""

    def __init__(self, guest, name):
        self.guest = guest
        self.sock = guest.connect(name)
        self.sock.settimeout(None)
        self.data = bytearray()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        try:
            while got := self.sock.recv(65536):
                self.data += got
        except OSError:
            pass

    def _write(self, data):
        try:
            self.sock.sendall(data)
        except OSError:
            pass

    def send(self, data):
        threading.Thread(target=self._write, args=(data,), daemon=True).start()

    def take(self, count, timeout=30):
        end = time.monotonic() + timeout
        while len(self.data) < count:
            if self.guest.vm.poll() is not None or time.monotonic() > end:
                raise RuntimeError(f"{len(self.data)} of {count} bytes from the guest")
            time.sleep(0.002)
        data = bytes(self.data[:count])
        del self.data[:count]
        return data

    def quiet(self, seconds=0.2):
        time.sleep(seconds)
        if self.data:
            raise RuntimeError(f"unexpected bytes {bytes(self.data[:16]).hex()}")


class Line:
    def __init__(self, guest):
        self.guest, self.wire = guest, None
        self.sent = self.taken = 0
        self.log_at = 0

    def new_log(self):
        text = (self.guest.run / "usb.log").read_text()
        return text[self.log_at:text.rfind("\n") + 1]

    def log(self):
        """What the device was told since the last call: whole lines."""
        new = self.new_log()
        self.log_at += len(new)
        return new

    def controls(self, log=None):
        found = re.findall(r"got control 0x([0-9a-f]+), value 0x([0-9a-f]+)",
                           self.log() if log is None else log)
        # without the standard requests of the enumeration
        return [(int(r, 16), int(v, 16)) for r, v in found if int(r, 16) & 0x7000 == 0x4000]

    def send(self, count):
        data = bytearray(self.guest.pattern(RX, self.sent, count))
        if self.guest.variant == "badbyte" and self.sent <= BAD_BYTE < self.sent + count:
            data[BAD_BYTE - self.sent] ^= 0x10
        self.sent += count
        self.wire.send(bytes(data))

    def check(self, data):
        want = self.guest.pattern(TX, self.taken, len(data))
        for i, (got, expected) in enumerate(zip(data, want)):
            self.guest.require(got == expected, f"byte {self.taken + i} from the guest is "
                               f"{got:02x}, expected {expected:02x}")
        self.taken += len(data)

    # ---- the guest's requests; what they return is the answer ----

    def plug(self):
        self.log()
        self.wire = Wire(self.guest, "line")

    def opened(self):
        """A client's bind: reset, 9600 8N1, DTR and RTS, no flow control."""
        log = self.log()
        got = self.controls(log)
        want = [(RESET, 0), (SET_DATA, 8), (SET_BAUD, 0x4138), (MODEM_CTRL, 0x303),
                (FLOW_CTRL, 0), (MODEM_STAT, 0)]
        self.guest.require(got[-6:] == want and "baud rate 9600\n" in log,
                           f"requests of the bind: {got}")
        self.guest.passed("the device was reset and set to 9600 8N1, DTR and RTS on")

    def transfer(self, out, into):
        self.guest.answer()
        self.send(into)
        self.check(self.wire.take(out))

    def line(self, asked, rate, data, parity, stop, flow):
        log = self.log()
        for text in (f"parity {parity}, data bits {data}, stop bits {stop}\n",
                     f"baud rate {rate}\n", f"flow control {flow}\n"):
            self.guest.require(text in log, f"no {text.strip()!r} in {log!r}")
        self.guest.require(abs(int(rate) - int(asked)) <= int(asked) * 0.03,
                           f"{rate} baud for {asked}")

    def untouched(self):
        self.guest.require(not (got := self.controls()), f"refused settings sent {got}")

    def restored(self, data, value):
        """The device refused mark parity: the old line is set again."""
        log = self.log()
        got = self.controls(log)
        self.guest.require("unsupported parity" in log and
                           got == [(SET_DATA, 0x308), (SET_DATA, int(data) | int(value))],
                           f"requests after a refused one: {got}")

    def outputs(self, value):
        got = self.controls()
        self.guest.require(got == [(MODEM_CTRL, int(value, 16)), (MODEM_STAT, 0)],
                           f"modem requests {got}")

    def broken(self, count):
        """BREAK waits for the data, which has to be here already."""
        self.check(self.wire.take(count, 1))
        got = [c for c in self.controls() if c[0] != MODEM_STAT]
        self.guest.require(got == [(SET_DATA, 0x4008), (SET_DATA, 0x0008)],
                           f"requests of a break: {got}")
        self.guest.passed("break bit set and cleared")

    def breaking(self):
        end = time.monotonic() + 9
        while (SET_DATA, 0x4008) not in self.controls(self.new_log()):
            self.guest.require(time.monotonic() < end, "no break")
            time.sleep(0.01)

    def do_break(self):
        self.guest.command("chardev-send-break", id="line")
        self.send(1)        # xHCI looks at the endpoint again only for data

    def xoff(self):
        self.log()
        self.wire.send(XOFF + b"x")

    def held(self, char):
        """XOFF holds the queue but not SEND_XCHAR."""
        self.guest.require(self.wire.take(1) == bytes([char]), "SEND_XCHAR")
        self.wire.quiet()
        self.guest.passed("nothing but the urgent character came after XOFF")

    def xon(self, count):
        self.wire.quiet()   # nor do flushed bytes come later
        self.guest.answer()
        self.wire.send(XON)
        want = bytes(c | 0x80 for c in self.guest.pattern(LATE, 0, count))
        self.guest.require(self.wire.take(count) == want, "data after XON")

    def fill(self, count):
        self.wire.send(bytes(c | 0x80 for c in self.guest.pattern(FILL, 0, count)))
        self.guest.require(self.wire.take(1) == XOFF, "no XOFF from the guest")
        self.wire.quiet()

    def resumed(self):
        self.guest.require(self.wire.take(1) == XON, "no XON from the guest")
        self.wire.quiet()
        self.guest.passed("XOFF came while the guest was slow, then XON")

    def burst(self, count):
        self.send(count)

    def closed(self, count):
        self.check(self.wire.take(count))
        self.wire.quiet()
        got = self.controls()
        self.guest.require(got[-1:] == [(MODEM_CTRL, 0x300)], f"requests of the unbind: {got}")
        self.wire.send(b"stale" * 20)
        time.sleep(0.3)     # until the device has it
        self.guest.passed(f"{count} bytes sent before the unbind, then DTR and RTS off")

    def unplug(self, after):
        """Pull the plug once this much more has come from the guest."""
        self.guest.answer()
        self.send(1 << 18)
        self.check(self.wire.take(after))
        self.before = after
        self.guest.command("device_del", id="serial")

    def lost(self, count):
        """The driver counted this many bytes as sent since unplug()."""
        time.sleep(0.2)
        rest = len(self.wire.data)
        self.check(self.wire.take(rest))
        extra = self.before + rest - count
        self.guest.require(0 <= extra <= 512, f"the guest counts {count} bytes, "
                           f"{count + extra} came")
        self.guest.passed(f"every byte that the driver reported as sent has come, and {extra} more")

    # ---- the braille display ----

    def braille(self):
        self.log()
        self.wire = Wire(self.guest, "dots")
        self.guest.command("device_add", driver="usb-braille", id="braille", bus="usb.0",
                           chardev="dots")

    def packet(self, code, size):
        """A Baum packet from the guest: ESC, code, data with every ESC doubled."""
        got = self.wire.take(1)
        while len(got) < 2 + size + (got[1:].count(ESC) + 1) // 2:
            got += self.wire.take(1)
        self.guest.require(got[:2] == ESC + bytes([code]), f"Baum packet {got.hex()}")
        return got[2:].replace(ESC + ESC, ESC)

    def reply(self, *data):
        self.wire.send(ESC + bytes(data).replace(ESC, ESC + ESC))

    def display(self, cells):
        """A Vario with this many cells."""
        self.guest.answer()
        self.packet(0x84, 0)
        self.reply(0x84, *f"Baum Vario{cells}".ljust(16).encode())
        self.packet(0x8A, 0)
        self.reply(0x8A, *b"00000027")
        shown = self.packet(0x01, cells)
        want = bytearray(self.guest.pattern(CELLS, 0, cells))
        want[0] = want[26] = want[cells - 1] = ESC[0]
        self.guest.require(shown == want, f"cells {shown.hex()}, expected {want.hex()}")
        self.guest.passed(f"the display shows the guest's {cells} cells")
        # Routing key 27, which is ESC, and the middle key on the left. In one
        # piece, as separate writes could change places.
        self.wire.send(b"\x1b\x27\x1b\x1b" b"\x1b\x27\x00" b"\x1b\x24\x02" b"\x1b\x24\x00")

    def unbound(self):
        self.wire.quiet()   # XOFF held all of it
        got = self.controls()
        self.guest.require(got[-1:] == [(MODEM_CTRL, 0x300)], f"requests of the unbind: {got}")
        self.guest.command("device_del", id="braille")


def drive(guest):
    line = Line(guest)
    while True:
        if guest.variant == "badbyte" and line.sent > BAD_BYTE:
            guest.wait_for(r"FAIL: uftdi: byte .*")
            return
        name, *args = guest.request(r"(.*)")[1].split()
        if name == "bye":
            guest.answer()
            return
        if name not in ("line", "restored", "outputs"):
            args = [int(a) for a in args]
        # transfer, xon, unplug and display answer before they have finished
        getattr(line, name)(*args)
        if name not in ("transfer", "xon", "unplug", "display"):
            guest.answer()
