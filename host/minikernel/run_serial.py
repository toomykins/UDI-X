#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Boot a serial port minikernel test and be the other end of the port.

The port is one end of a local socketpair handed to QEMU. MK_SERIAL_FAULT makes
this end misbehave, and the run must then fail: rx-corrupt and rx-drop change or
lose one byte on its way to the guest, tx-corrupt one byte from the guest.
"""

import json
import os
from pathlib import Path
import re
import select
import socket
import subprocess
import sys
import time

# Keep in step with the guest tests (kernel/vioserial.c and uart.c).
SIZES = (1, 2, 63, 64, 65, 255, 256, 257, 511, 512, 513, 1024, 4095, 4096, 4097, 10000)
BULK = 65536
WINDOW = 4096
WAITING = 3000
# kernel/uart.c only
UART_BULK = 32768
POLLED = 320
PAUSED = 500
SLOW = 9100
EXCESS = 12000
UNBOUND = 32
FIFO = 16
XON, XOFF = b"\x11", b"\x13"
TX, RX = 0, 1
TIMEOUT = 20
FAULT_AT = 1000

# mode: QEMU devices on chardev "port", drivers bound once, passed checks
MODES = {
    "vioserial": (("virtio-serial-pci,id=serial,addr=4", "virtconsole,bus=serial.0,chardev=port"),
                  ("vioserial", "serialmap"), 13),
    # The 2-port card has another PCI ID and must stay unbound.
    "uart": (("pci-serial,chardev=port,addr=4", "pci-serial-2x,addr=5"),
             ("udi_uart", "serialmap"), 21),
}


def payload(direction, start, count):
    def byte(i):
        if i < 256:
            return i if direction == TX else 255 - i
        i = (i + (direction << 24)) * 2654435761 & 0xFFFFFFFF
        i ^= i >> 15
        return (i * 2246822507 & 0xFFFFFFFF) >> 24

    return bytes(byte(i) for i in range(start, start + count))


class Port:
    def __init__(self, sock, vm, log, fault):
        self.sock, self.vm, self.log, self.fault = sock, vm, log, fault
        self.pos = [0, 0]
        self.seen = set()

    def lines(self, *, complete_only=False):
        if not self.log.exists():
            return []
        text = self.log.read_text(errors="replace")
        # QEMU writes one character at a time. A partial RESUME or SENT
        # count can already match the pattern and shorten the transfer.
        if complete_only:
            return text.split("\n")[:-1]
        return text.splitlines()

    def check_guest(self):
        for line in self.lines():
            if line.startswith("FAIL:"):
                raise RuntimeError(f"guest: {line}")

    def wait_for(self, pattern):
        end = time.monotonic() + TIMEOUT
        while time.monotonic() < end:
            exited = self.vm.poll() is not None
            self.check_guest()
            for line in self.lines(complete_only=True):
                match = re.fullmatch(pattern, line)
                if match:
                    return match
            if exited:
                break
            time.sleep(0.02)
        raise RuntimeError(f"expected guest message {pattern!r}")

    def outgoing(self, count):
        """The next bytes for the guest, with the fault if it falls into them."""
        start = self.pos[RX]
        self.pos[RX] += count
        data = bytearray(payload(RX, start, count))
        if start <= FAULT_AT < start + count:
            if self.fault == "rx-corrupt":
                data[FAULT_AT - start] ^= 0x01
            elif self.fault == "rx-drop":
                del data[FAULT_AT - start]
        return bytes(data)

    def check(self, data):
        start = self.pos[TX]
        if self.fault == "tx-corrupt" and start <= FAULT_AT < start + len(data):
            data = bytearray(data)
            data[FAULT_AT - start] ^= 0x01
        want = payload(TX, start, len(data))
        for i, (got, expected) in enumerate(zip(data, want)):
            if got != expected:
                raise RuntimeError(f"tx byte {start + i} is {got:02x}, expected {expected:02x}")
        self.seen.update(data)
        self.pos[TX] += len(data)

    def transfer(self, receive=0, send=0):
        """Receive exactly this much and send this much, both at once."""
        data = self.outgoing(send)
        end = time.monotonic() + TIMEOUT
        while receive or data:
            if time.monotonic() >= end:
                self.check_guest()
                raise RuntimeError(f"timeout: {receive} bytes missing after tx byte "
                                   f"{self.pos[TX]}, {len(data)} not sent")
            readable, writable, _ = select.select(
                [self.sock] if receive else [], [self.sock] if data else [], [], 0.2)
            if not readable and not writable:
                self.check_guest()
            if readable:
                got = self.sock.recv(min(receive, 65536))
                if not got:
                    self.check_guest()
                    raise RuntimeError(f"port closed, {receive} bytes missing")
                self.check(got)
                receive -= len(got)
            if writable:
                data = data[self.sock.send(data):]

    def round_trip(self):
        for out, into in zip(SIZES, reversed(SIZES)):
            self.transfer(receive=out)
            self.transfer(send=into)

    def expect(self, want):
        """Receive flow control characters, which are not part of the stream."""
        got = b""
        while len(got) < len(want):
            if not select.select([self.sock], [], [], TIMEOUT)[0]:
                self.check_guest()
                raise RuntimeError(f"received {got.hex()}, expected {want.hex()}")
            data = self.sock.recv(len(want) - len(got))
            if not data:
                raise RuntimeError("port closed")
            got += data
        if got != want:
            raise RuntimeError(f"received {got.hex()}, expected {want.hex()}")

    def settle(self, step):
        """After a stall, take what the card sent. The guest may have reset the
        card's FIFO, so its last bytes can be missing."""
        count = int(self.wait_for(rf"UART SENT {step} (\d+)")[1])
        end = self.pos[TX] + count
        self.transfer(receive=count - FIFO)
        self.wait_for(f"UART DRAINED {step}")
        if select.select([self.sock], [], [], 0)[0]:
            self.check(self.sock.recv(65536))
        if self.pos[TX] > end:
            raise RuntimeError(f"{self.pos[TX] - end} bytes more than the driver counted")
        self.pos[TX] = end
        self.transfer(send=1)       # the guest waits for this before it goes on


def send_break(sock):
    """Have QEMU signal a line break on the port, over QMP."""
    sock.settimeout(TIMEOUT)
    with sock.makefile("rw") as qmp:
        if "QMP" not in json.loads(qmp.readline()):
            raise RuntimeError("no QMP greeting")
        for request in ({"execute": "qmp_capabilities"},
                        {"execute": "chardev-send-break", "arguments": {"id": "port"}}):
            qmp.write(json.dumps(request) + "\n")
            qmp.flush()
            reply = json.loads(qmp.readline())
            if "return" not in reply:
                raise RuntimeError(f"{request['execute']}: {reply}")


def exercise(port):
    port.wait_for("VIOSERIAL START")
    for _ in range(3):
        port.round_trip()
    if len(port.seen) != 256:
        raise RuntimeError(f"only {len(port.seen)} byte values received")
    port.wait_for("VIOSERIAL HOLD")
    port.transfer(send=BULK)
    port.wait_for("VIOSERIAL DUPLEX")
    for _ in range(BULK // WINDOW):
        port.transfer(receive=WINDOW, send=WINDOW)
    port.wait_for("VIOSERIAL UNBOUND")
    port.transfer(send=WAITING)
    resume = port.wait_for(r"VIOSERIAL RESUME (\d+)")
    port.transfer(receive=int(resume[1]))
    port.round_trip()


def exercise_uart(port, monitor):
    port.wait_for("UART START")
    for _ in range(3):
        port.round_trip()
    if len(port.seen) != 256:
        raise RuntimeError(f"only {len(port.seen)} byte values received")
    port.wait_for("UART DUPLEX")
    for _ in range(UART_BULK // WINDOW):
        port.transfer(receive=WINDOW, send=WINDOW)
    port.wait_for("UART POLLED")
    port.transfer(receive=POLLED)
    port.transfer(send=POLLED)
    port.wait_for("UART XOFF")
    port.sock.send(XOFF)
    port.transfer(send=1)
    port.wait_for("UART PAUSED")
    if select.select([port.sock], [], [], 0)[0]:
        raise RuntimeError("the guest sent after XOFF")
    port.sock.send(XON)
    port.transfer(receive=PAUSED)
    port.wait_for("UART HOLD")
    port.transfer(send=SLOW)
    port.expect(XOFF + XON)
    port.wait_for("UART BREAK")
    send_break(monitor)
    port.settle(0)
    port.wait_for("UART UNBOUND")
    port.transfer(send=UNBOUND)
    port.settle(1)
    port.wait_for("UART EXCESS")
    port.transfer(send=EXCESS)
    port.wait_for("UART AGAIN")
    port.transfer(send=64)
    port.round_trip()


def main():
    mode, directory, success, *args = sys.argv[1:]
    devices, drivers, passed = MODES[mode]
    log = Path(directory) / "boot.log"
    fault = os.environ.get("MK_SERIAL_FAULT", "")
    if fault not in ("", "rx-corrupt", "rx-drop", "tx-corrupt"):
        raise ValueError(f"unknown MK_SERIAL_FAULT {fault!r}")
    ours, theirs = socket.socketpair()
    fds = [theirs]
    args += ["-serial", f"file:{log}", "-chardev", f"socket,id=port,fd={theirs.fileno()}"]
    if mode == "vioserial":
        # QEMU's virtconsole drops output that does not fit here. Both tests keep
        # less than this unread; the kernel limits the size to net.core.wmem_max.
        theirs.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
    else:
        # pci-serial waits instead: the default size makes it stall soon.
        monitor, qmp = socket.socketpair()
        fds.append(qmp)
        args += ["-chardev", f"socket,id=qmp,fd={qmp.fileno()}", "-mon", "chardev=qmp,mode=control"]
    ours.setblocking(False)
    for device in devices:
        args += ["-device", device]
    with subprocess.Popen(args, stdin=subprocess.DEVNULL,
                          pass_fds=[s.fileno() for s in fds]) as vm:
        try:
            for s in fds:
                s.close()
            port = Port(ours, vm, log, fault)
            try:
                if mode == "uart":
                    exercise_uart(port, monitor)
                else:
                    exercise(port)
            except ConnectionError:
                port.check_guest()      # QEMU has gone: the guest may say why
                raise
            rc = vm.wait(timeout=TIMEOUT)
        finally:
            if vm.poll() is None:
                vm.kill()
            if log.exists():
                print(log.read_text(errors="replace"), end="")
    extra = ours.recv(1)
    if extra:
        raise RuntimeError(f"unexpected byte {extra.hex()} from the guest after "
                           f"{port.pos[TX]} checked bytes")
    port.check_guest()
    lines = port.lines()
    if args[0] == "qemu-system-aarch64" and lines[-1:] != ["MK EXIT: 0"]:
        raise RuntimeError("no successful guest exit before PSCI power-off")
    if rc != int(success) or f"MK {mode.upper()} RESULT: {passed} passed, 0 failed" not in lines:
        raise RuntimeError(f"guest did not finish successfully (QEMU exit {rc})")
    if sum(line.startswith(f"PASS: {mode} ") for line in lines) != passed:
        raise RuntimeError(f"expected {passed} passed checks")
    for driver in drivers:
        if sum(bool(re.match(rf"udi: bound {driver} +#\d", line)) for line in lines) != 1:
            raise RuntimeError(f"expected one binding for {driver}")
    if not any(re.fullmatch(rf"PASS: {mode} IRQ \d+ delivered [1-9]\d* interrupts", line)
               for line in lines):
        raise RuntimeError("no interrupt count")
    # udi_uart16550 logs nothing then: the guest reads the card's registers.
    if mode == "vioserial" and not any(
            re.fullmatch(r"vioserial: unbound \([1-9]\d* interrupts\)", line) for line in lines):
        raise RuntimeError("the driver did not report its unbind")
    print(f"RUN-QEMU {mode}: PASS ({port.pos[TX]} bytes from the guest, {port.pos[RX]} to it)")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
        sys.exit(f"FAIL: {exc}")
