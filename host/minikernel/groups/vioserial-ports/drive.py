# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Be the host's end of each port, and ask QEMU about the guest's end."""

import array
import fcntl
import re
import select
import termios
import time

LIMIT = 30


class Ports:
    def __init__(self, guest):
        self.guest = guest
        self.sock = {}

    def open(self, port):
        sock = self.guest.connect(f"p{port}")
        sock.setblocking(False)
        self.sock[port] = sock

    def close(self, port):
        self.sock.pop(port).close()

    def plug(self, port, name):
        # device_add's "name" clashes with that of guest.command()
        end = time.monotonic() + LIMIT
        while error := self.guest.monitor(
                f"device_add virtserialport,bus=a.0,nr={port},id=port{port},"
                f"chardev=p{port},name={name}"):
            # The device before it lets go of the chardev a little later.
            self.guest.require("is in use" in error and time.monotonic() < end, error)
            time.sleep(0.01)

    def exchange(self, *streams):
        """All at once, for each (port, out, in): send out, compare in."""
        todo = [[self.sock[port], port, bytearray(out), want, bytearray()]
                for port, out, want in streams]
        end = time.monotonic() + LIMIT
        while any(out or len(got) < len(want) for _, _, out, want, got in todo):
            if time.monotonic() > end:
                raise RuntimeError("timeout: " + ", ".join(
                    f"port {port}: {len(out)} not sent, {len(got)} of {len(want)} received"
                    for _, port, out, want, got in todo))
            readers = [t[0] for t in todo if len(t[4]) < len(t[3])]
            writers = [t[0] for t in todo if t[2]]
            readable, writable, _ = select.select(readers, writers, [], 0.2)
            for sock, port, out, want, got in todo:
                if sock in readable:
                    data = sock.recv(65536)
                    if not data:
                        raise RuntimeError(f"port {port} was closed")
                    got += data
                if sock in writable:
                    del out[:sock.send(out)]
        for _, port, _, want, got in todo:
            for i, (a, b) in enumerate(zip(got, want)):
                if a != b:
                    raise RuntimeError(f"port {port}: byte {i} is {a:02x}, not {b:02x}")
            self.guest.require(len(got) == len(want), f"port {port}: {len(got) - len(want)} "
                               "bytes too many")

    def taken(self, port):
        """Wait until QEMU has read everything. It drops the rest at a close."""
        end = time.monotonic() + LIMIT
        left = array.array("i", [1])
        while left[0]:
            fcntl.ioctl(self.sock[port], termios.TIOCOUTQ, left)
            self.guest.require(time.monotonic() < end, f"port {port}: {left[0]} bytes stay "
                               "in the socket")
            time.sleep(0.01)

    def quiet(self, port):
        time.sleep(0.1)
        ready = select.select([self.sock[port]], [], [], 0)[0]
        self.guest.require(not ready, f"port {port}: unexpected data or end")

    def state(self):
        """{port: (guest open, host open, throttled)} as QEMU has it."""
        found = re.findall(r"port (\d+), guest (\w+), host (\w+), throttle (\w+)",
                           self.guest.monitor("info qtree"))
        return {int(port): (guest, host, throttle) for port, guest, host, throttle in found}

    def expect(self, port, *want):
        """The guest's message may still be on its way."""
        end = time.monotonic() + LIMIT
        while self.state().get(port) != want:
            if time.monotonic() > end:
                raise RuntimeError(f"port {port}: {self.state().get(port)}, not {want}")
            time.sleep(0.01)


def request(guest, what):
    match = guest.request(what + r" (\d+) (\d+) (\d+)")
    return [int(n) for n in match.groups()]


def duplex(guest, ports, *streams):
    """For each (port, seed of the guest's data, its size, seed of ours, size)."""
    guest.request("duplex")
    ours = []
    for port, seed, size, back, count in streams:
        data = bytearray(guest.pattern(back, 0, count))
        if guest.variant == "corrupt" and port == 1:
            data[1000] ^= 1
        ours.append((port, data, guest.pattern(seed, 0, size)))
    guest.answer()
    if guest.variant == "corrupt":
        # Port 1 last: the guest stops at the wrong byte.
        for port, data, _ in sorted(ours, key=lambda one: one[0] == 1):
            ports.sock[port].send(data[:4096])
        guest.wait_for(r"FAIL: port 1: received byte 1000 .*")
        return
    ports.exchange(*ours)
    guest.request("compared")
    guest.answer()


def single(guest, ports):
    ports.open(0)
    ports.open(1)
    duplex(guest, ports, (0, 10, 8192, 20, 30000), (1, 11, 65536, 21, 65536))
    port, seed, size = request(guest, "send")
    ports.sock[port].sendall(guest.pattern(seed, 0, size))
    guest.answer()
    guest.request("half")
    guest.answer()
    guest.request("left")
    ports.expect(0, "off", "on", "off")
    ports.expect(1, "off", "on", "off")
    guest.answer()


def broken(guest, ports):
    guest.request("reloaded")
    ports.open(3)
    guest.answer()
    ports.exchange((3, guest.pattern(163, 0, 5000), guest.pattern(153, 0, 5000)))
    guest.request("compared")
    guest.passed("5000 bytes each way after the device failed")
    guest.answer()
    guest.request("left")
    ports.expect(3, "off", "on", "off")
    guest.answer()


def drive(guest):
    ports = Ports(guest)
    if guest.variant == "single":
        single(guest, ports)
        return
    ports.open(0)

    guest.request("ports")
    ports.expect(0, "on", "on", "off")
    ports.expect(1, "on", "off", "off")
    ports.expect(3, "on", "off", "off")
    ports.expect(7, "on", "off", "off")
    ports.expect(9, "off", "off", "off")
    guest.passed("QEMU sees ports 0, 1, 3 and 7 open in the guest, and 9 not")
    guest.answer()

    port, seed, size = request(guest, "open")
    ports.open(port)
    ports.exchange((port, b"", guest.pattern(seed, 0, size)))
    guest.passed(f"{size} bytes that the guest sent before port {port} was open")
    guest.answer()
    if guest.variant == "broken":
        broken(guest, ports)
        return

    ports.open(3)
    duplex(guest, ports, (0, 10, 8192, 20, 8192), (1, 11, 65536, 21, 65536),
           (3, 13, 65536, 23, 65536))
    if guest.variant == "corrupt":
        return
    guest.passed("139264 bytes each way over 3 ports compared")

    # Port 1 is not read, port 3 is.
    port, _, size = request(guest, "throttled")
    ports.expect(1, "on", "on", "on")
    guest.answer()
    ports.exchange((port, guest.pattern(43, 0, size), guest.pattern(33, 0, size)))
    port, seed, size = request(guest, "read")
    ports.exchange((port, b"", guest.pattern(seed, 0, size)))
    ports.quiet(port)
    guest.passed(f"{size} bytes from the stalled port {port}, and no more")
    guest.answer()

    for _ in range(3):
        port, _, _ = request(guest, "close")
        ports.close(port)
        guest.answer()
        port, seed, size = request(guest, "open")
        ports.open(port)
        guest.answer()
        ports.exchange((port, b"", guest.pattern(seed, 0, size)))
        ports.quiet(port)
        guest.request("compared")
        guest.answer()
    guest.passed("each new reader got its 3000 bytes and nothing older")

    port, seed, size = request(guest, "last")
    ports.exchange((port, guest.pattern(seed, 0, size), b""))
    ports.taken(port)
    ports.close(port)
    ports.expect(port, "on", "off", "off")
    guest.answer()
    port, seed, size = request(guest, "first")
    ports.open(port)
    ports.exchange((port, guest.pattern(seed, 0, size), b""))
    ports.expect(port, "on", "on", "off")
    guest.answer()

    for _ in range(2):              # by DTR, then by an unbind
        port, seed, size = request(guest, "shut")
        ports.expect(port, "off", "on", "off")
        ports.exchange((port, guest.pattern(seed, 0, size), b""))
        guest.answer()
        port, _, _ = request(guest, "ready")
        ports.expect(port, "on", "on", "off")
        guest.answer()
    guest.passed("QEMU saw the guest's end close and open")

    port, _, _ = request(guest, "unplug")
    ports.expect(port, "on", "on", "on")
    guest.command("device_del", id=f"port{port}")
    guest.require(port not in ports.state(), f"port {port} is still plugged in")
    guest.answer()

    guest.request("plug")
    ports.close(3)                  # with what the old port had sent
    ports.plug(3, "org.udi-x.second")
    ports.plug(5, "org.udi-x.five")
    ports.expect(3, "on", "off", "off")
    guest.command("stop")           # the guest sees both messages together
    guest.command("device_del", id="port3")
    ports.plug(3, "org.udi-x.third")
    guest.command("cont")
    guest.answer()
    guest.request("plugged")
    ports.open(3)
    ports.open(5)
    guest.answer()
    ports.exchange(*[(port, guest.pattern(120 + port, 0, 5000),
                      guest.pattern(110 + port, 0, 5000)) for port in (1, 3, 5)])
    guest.request("compared")
    guest.passed("new ports 3 and 5 carry data, as does port 1")
    guest.answer()

    guest.request("left")
    for port in (0, 1, 3, 5):
        ports.expect(port, "off", "on", "on" if port == 1 else "off")
    guest.passed("QEMU sees every port closed in the guest")
    guest.answer()
