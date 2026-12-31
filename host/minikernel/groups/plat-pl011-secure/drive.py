# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far ends of both UARTs. Each has its own data in each direction."""

import socket
import threading

TX_SEED, RX_SEED = 10, 20           # as in test.c


class Port:
    def __init__(self, guest, number):
        self.guest, self.number = guest, number
        self.wire = guest.connect(f"port{number}")
        self.wire.settimeout(30)
        self.sent = self.received = 0
        self.heard = b""

    def right(self, data):
        return data == self.guest.pattern(TX_SEED + self.number, self.received, len(data))

    def listen(self, count):
        """QEMU's PL011 stops the guest while nobody reads, so always read."""
        self.heard = b""
        try:
            while len(self.heard) < count and (part := self.wire.recv(count - len(self.heard))):
                self.heard += part
        except (socket.timeout, ConnectionResetError):
            pass        # too few bytes, which the caller checks

    def start(self, count):
        self.reader = threading.Thread(target=self.listen, args=(count,), daemon=True)
        self.reader.start()

    def give(self, count):
        try:
            self.wire.sendall(self.guest.pattern(RX_SEED + self.number, self.sent, count))
        except (BrokenPipeError, ConnectionResetError):
            pass        # the guest has already failed and says why
        self.sent += count


def drive(guest):
    ports = [Port(guest, 0), Port(guest, 1)]
    # In the variant the guest stops at the first wrong byte.
    while request := guest.wait_for(r"HOST: (\w+) (\d+) (\d+)|MK GROUP RESULT.*|FAIL: port .*"):
        if not request[1]:
            return
        verb, mask, count = request[1], int(request[2]), int(request[3])
        chosen = [port for port in ports if mask >> port.number & 1]
        if verb == "move":
            for port in chosen:
                port.start(count)
            guest.answer()
            for port in chosen:
                port.give(count)
        elif verb == "moved":
            for port in chosen:
                port.reader.join()
                guest.require(len(port.heard) == count and port.right(port.heard),
                              f"port {port.number}: {len(port.heard)} of {count} bytes, or wrong ones")
                port.received += count
            guest.passed(f"{count} bytes each way on ports {[p.number for p in chosen]}")
            guest.answer()
        elif verb == "listen":
            for port in chosen:
                port.wire.settimeout(1)
                port.start(1 << 20)
            guest.answer()
        elif verb == "heard":
            port, = chosen
            port.reader.join()
            guest.require(port.right(port.heard), f"port {port.number}: wrong data before the unbind")
            guest.answer(str(len(port.heard)))
        else:
            raise RuntimeError(f"unknown request {request[0]}")
