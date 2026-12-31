# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's side of two ivshmem devices.

ivshmem-plain shares a file. For ivshmem-doorbell this script is the server,
which hands out the shared memory and the eventfds, and also the peer that
the guest exchanges doorbells with. The messages are described in QEMU's
docs/specs/ivshmem-spec.rst.
"""

import array
import mmap
import os
import select
import socket
import struct
import threading
import time

GUEST, PEER, LATE_PEER = 5, 9, 77      # IDs
SIZE = 1 << 20
ROUNDS = 50


class Server:
    """QEMU listens and waits for the server before it creates the device, so
    the server connects from a thread while drive_group.py starts QEMU."""

    def __init__(self, vectors):
        fd = os.memfd_create("ivshmem")
        os.ftruncate(fd, SIZE)
        self.shm = mmap.mmap(fd, SIZE)
        self.fd = fd
        self.guest = self.eventfds(vectors)     # rings the guest
        self.peer = self.eventfds(max(vectors, 4))
        self.error = None
        self.sock = socket.socket(socket.AF_UNIX)
        self.thread = threading.Thread(target=self.connect, daemon=True)
        self.thread.start()

    @staticmethod
    def eventfds(count):
        return [os.eventfd(0, os.EFD_NONBLOCK | os.EFD_CLOEXEC) for _ in range(count)]

    def send(self, number, fd=None):
        rights = [] if fd is None else [
            (socket.SOL_SOCKET, socket.SCM_RIGHTS, array.array("i", [fd]))]
        self.sock.sendmsg([struct.pack("<q", number)], rights)

    def connect(self):
        try:
            for _ in range(200):
                try:
                    self.sock.connect("peers")
                    break
                except (FileNotFoundError, ConnectionRefusedError):
                    time.sleep(0.05)
            self.send(0)                # protocol version
            self.send(GUEST)
            self.send(-1, self.fd)
            for fd in self.peer:
                self.send(PEER, fd)
            for fd in self.guest:
                self.send(GUEST, fd)
        except OSError as exc:
            self.error = exc

    def ring(self, vector):
        os.eventfd_write(self.guest[vector], 1)


def rung(fds):
    """{vector: rings} since the last call."""
    counts = {}
    for vector, fd in enumerate(fds):
        try:
            counts[vector] = os.eventfd_read(fd)
        except BlockingIOError:
            pass
    return counts


def wait_rung(fds, timeout=10):
    ready = select.poll()
    for fd in fds:
        ready.register(fd, select.POLLIN)
    ready.poll(timeout * 1000)
    return rung(fds)


# drive_group.py runs this module in the run's directory, whose name ends in
# the variant.
VARIANT = os.path.basename(os.getcwd()).partition(".")[2]
SERVER = Server({"fewer": 2, "many": 256}.get(VARIANT, 4))


def plain(guest):
    path = guest.run / "plain.img"
    last = path.stat().st_size - 5000
    data = bytearray(guest.pattern(1, 0, 100000))
    if guest.variant == "corrupt":
        data[77777] ^= 0x10
    guest.request("plain fill")
    with open(path, "r+b") as file:
        file.write(data)
        file.seek(last)
        file.write(guest.pattern(2, 0, 5000))
    guest.answer()
    if guest.variant == "corrupt":
        guest.wait_for(r"FAIL: ivshmem-plain: .*")
        return False

    guest.request("plain check")
    want = bytearray(guest.pattern(1, 0, 100000)).ljust(last + 5000, b"\0")
    want[last:] = guest.pattern(2, 0, 5000)
    want[50001:50001 + 40002] = guest.pattern(3, 0, 40002)
    want[last + 4001:] = guest.pattern(4, 0, 999)
    at = 200000
    for skew in range(4):
        for count in range(1, 10):
            want[at + skew:at + skew + count] = guest.pattern(at, 0, count)
            at += 16
    have = path.read_bytes()
    wrong = next((i for i, (a, b) in enumerate(zip(have, want)) if a != b), None)
    guest.require(have == want, f"plain.img: byte {wrong} is wrong")
    guest.passed(f"all {len(have)} bytes of plain.img as expected")
    guest.answer()
    return True


def doorbell(guest):
    server = SERVER
    guest.request("doorbell fill")
    server.shm[4096:4096 + 70000] = guest.pattern(5, 0, 70000)
    guest.answer()
    guest.request("doorbell check")
    want = bytearray(SIZE)
    want[4096:4096 + 70000] = guest.pattern(5, 0, 70000)
    want[SIZE - 9001:] = guest.pattern(6, 0, 9001)
    guest.require(server.shm[:] == want, "wrong bytes in the server's memory")
    guest.passed("the server's memory has the guest's bytes")
    # Before the answer: after it the guest goes on to its first ring.
    guest.require(rung(server.peer) == {}, "a ring before the guest sent any")
    guest.answer()

    # Guest to host: each vector alone, then rings that must go nowhere.
    for _ in range(4):
        vector = int(guest.request(r"rang (\d+)")[1])
        got = wait_rung(server.peer)
        guest.require(got == {vector: 1}, f"vector {vector} arrived as {got}")
        guest.answer()
    guest.request("rang nobody")
    time.sleep(0.3)
    guest.require(rung(server.peer) == {}, "a ring for somebody else arrived")
    guest.passed("each doorbell of the guest rang the right eventfd once")
    guest.answer()

    # Host to guest, a vector at a time.
    while (line := guest.request(r"ring (\d+|done)")[1]) != "done":
        server.ring(int(line))
        guest.answer()
    guest.answer()

    # The guest writes a number and rings, the host answers with its square.
    guest.request("echo")
    guest.answer()
    for i in range(ROUNDS):
        got = wait_rung(server.peer)
        guest.require(got == {1: 1}, f"round {i}: rings {got}")
        number, = struct.unpack_from("<I", server.shm, 64)
        server.shm[68:72] = struct.pack("<I", number * number & 0xFFFFFFFF)
        server.ring(1)
    guest.passed(f"{ROUNDS} numbers squared")

    # One peer leaves and another one comes. QEMU takes the messages in order
    # when it gets to them, so the guest rings until the new one hears it.
    guest.request("replace")
    late = server.eventfds(2)
    server.send(PEER)
    for fd in late:
        server.send(LATE_PEER, fd)
    guest.answer()
    for _ in range(100):
        guest.request("rang the new peer")
        got = wait_rung(late, 0.1)
        guest.answer("yes" if got else "no")
        if got:
            break
    guest.require(set(got) == {1}, f"the new peer heard {got}")
    guest.request("rang the old peer")
    time.sleep(0.3)
    guest.require(rung(server.peer) == {}, "the old peer still hears rings")
    guest.passed("rings follow the peers that come and go")
    guest.answer()

    # After unbind the device must not write to the driver's page any more.
    bar1 = int(guest.request(r"unbinding ([0-9a-f]+)")[1], 16)
    address, upper, data = guest.words(bar1, 3)
    page = address & ~0xFFF
    guest.require(upper == 0 and data != 0, "MSI-X entry 0")
    guest.answer()
    guest.request("unbound")
    before = guest.memory(page, 4096)
    server.ring(0)
    # QEMU empties the eventfd and sends the message in one step, so once the
    # eventfd is empty the next monitor command sees the result.
    end = time.monotonic() + 10
    while select.select([server.guest[0]], [], [], 0)[0]:
        guest.require(time.monotonic() < end, "QEMU did not take the ring")
        time.sleep(0.01)
    guest.require(guest.memory(page, 4096) == before, "a message after unbind")
    guest.passed(f"a ring after unbind leaves the page at {page:#x} alone")
    guest.answer()


def drive(guest):
    SERVER.thread.join(10)
    guest.require(SERVER.error is None, f"server: {SERVER.error}")
    if plain(guest):
        doorbell(guest)
