# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of 32 serial ports. test.c describes the streams."""

import fcntl
import select
import struct
import termios
import time

TX_SEED, RX_SEED = 40, 80
PORTS = 32
ALONE, ALL, POLLED, BURST = 200, 4096, 160, 3
XON, XOFF = b"\x11", b"\x13"
TIMEOUT = 25


class Port:
    def __init__(self, guest, number):
        self.guest, self.number = guest, number
        self.sock = guest.connect(f"port{number}")
        self.sock.setblocking(False)
        self.sent = self.received = 0
        self.values = set()

    def check(self, data):
        want = self.guest.pattern(TX_SEED + self.number, self.received, len(data))
        self.guest.require(data == want, f"port {self.number}: wrong data within "
                           f"{len(data)} bytes from {self.received}")
        self.received += len(data)
        self.values.update(data)

    def outgoing(self, count):
        self.sent += count
        return self.guest.pattern(RX_SEED + self.number, self.sent - count, count)

    def pending(self):
        return bool(select.select([self.sock], [], [], 0)[0])

    def unread(self):
        """Whether QEMU has yet to read some of what was sent."""
        return struct.unpack("i", fcntl.ioctl(self.sock, termios.TIOCOUTQ, bytes(4)))[0] != 0


def transfer(guest, ports, receive=0, send=0):
    """Receive and send this much on each of the ports, all at once."""
    data = {p: p.outgoing(send) for p in ports}
    missing = dict.fromkeys(ports, receive)
    by_sock = {p.sock: p for p in ports}
    end = time.monotonic() + TIMEOUT
    while any(missing.values()) or any(data.values()):
        readable, writable, _ = select.select(
            [p.sock for p in ports if missing[p]], [p.sock for p in ports if data[p]], [], 0.2)
        for p in map(by_sock.get, readable):
            got = p.sock.recv(missing[p])
            guest.require(got, f"port {p.number} closed")
            p.check(got)
            missing[p] -= len(got)
        for p in map(by_sock.get, writable):
            data[p] = data[p][p.sock.send(data[p]):]
        guest.require(time.monotonic() < end, "timeout: " + ", ".join(
            f"port {p.number}: {missing[p]} bytes to receive" for p in ports if missing[p]))


def flood(guest, port):
    """Send while the guest does not read, until the driver says XOFF.

    The guest is then told how much there is, and reads it. Return after XON.
    """
    total = 0
    end = time.monotonic() + TIMEOUT
    while not port.pending():
        guest.require(time.monotonic() < end and total < 16384, f"no XOFF after {total} bytes")
        # The driver has room for 128 bytes after its XOFF, so never have more
        # than 64 under way.
        if not port.unread():
            port.sock.sendall(port.outgoing(64))
            total += 64
        time.sleep(0.001)
    guest.require(port.sock.recv(16) == XOFF, "not a single XOFF")
    guest.answer(str(total))
    guest.require(select.select([port.sock], [], [], TIMEOUT)[0], "no XON")
    guest.require(port.sock.recv(16) == XON, "not a single XON")
    guest.passed(f"port {port.number}: XOFF after {total} unread bytes, then XON")


def drive(guest):
    ports = [Port(guest, i) for i in range(PORTS)]
    alone = 0
    while True:
        what, *args = guest.request("(.*)")[1].split()
        port = ports[int(args[0])] if args else None
        count = int(args[1]) if len(args) > 1 else 0
        if what == "only" and guest.variant == "crossed" and port.number == 1:
            # Its bytes come out of the socket for port 2.
            guest.answer()
            select.select([ports[2].sock], [], [], TIMEOUT)
            wrong = ports[2].sock.recv(ALONE)
            guest.require(wrong == guest.pattern(TX_SEED + 1, 0, len(wrong)) and wrong,
                          "port 1's data is not on the swapped cable")
            ports[2].sock.sendall(ports[2].outgoing(ALONE))
            guest.wait_for(r"FAIL: port 1: received byte \d+ is .*")
            return
        if what == "only":
            guest.answer()
            transfer(guest, [port], receive=ALONE)
            # The guest waits, so anything else has been sent by now.
            for other in ports:
                guest.require(not other.pending(),
                              f"port {other.number} sent during port {port.number}'s turn")
            transfer(guest, [port], send=ALONE)
            alone += 1
        elif what == "all":
            guest.answer()
            transfer(guest, ports, receive=ALL, send=ALL)
            guest.require(all(len(p.values) == 256 for p in ports), "some byte values never came")
            guest.passed(f"{ALL} bytes each way on {PORTS} ports at once, every byte value")
        elif what == "polled":
            guest.answer()
            transfer(guest, ports[:24], receive=POLLED, send=POLLED)
        elif what == "burst":       # after the answer, for which the driver runs
            guest.answer()
            port.sock.sendall(port.outgoing(BURST))
        elif what == "xoff":
            port.sock.sendall(XOFF + port.outgoing(1))
            guest.answer()
        elif what == "xon":
            guest.require(not port.pending(), "data after XOFF")
            port.sock.sendall(XON)
            transfer(guest, [port], receive=count)
            guest.passed(f"port {port.number} was silent from XOFF to XON")
            guest.answer()
        elif what == "flood":
            flood(guest, port)
        elif what == "late":
            transfer(guest, [port], receive=count)
            guest.answer()
        elif what == "break":
            guest.command("chardev-send-break", id=f"port{port.number}")
            guest.answer()
        elif what == "silent":
            time.sleep(0.1)
            guest.require(not any(p.pending() for p in ports), "a port sent something")
            guest.answer()
        elif what == "done":        # it has everything, so the sockets may close
            guest.answer()
            break
        else:
            raise RuntimeError(f"unknown request {what}")
    guest.passed(f"{alone} turns of single ports, {ALONE} bytes each way and silence on the others")
