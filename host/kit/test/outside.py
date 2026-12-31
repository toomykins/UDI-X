# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""
What is on the other side of QEMU's devices: the images of the disks, and a program that
plays the network. Both work out by themselves what the kernel of traffic.c must have done, and
compare every byte. Nothing here believes what the kernel prints.
"""
import random
import re
import select
import socket
import struct
import threading
import time
import zlib


class Wrong(Exception):
    pass


def number_of(text, label):
    found = re.search(re.escape(label) + r" (\d+)", text)
    if not found:
        raise Wrong(f"it did not print {label!r}")
    return int(found[1])


def difference(got, wanted):
    if len(got) != len(wanted):
        return f"{len(got)} bytes, not {len(wanted)}"
    at = next(i for i in range(len(got)) if got[i] != wanted[i])
    return f"byte {at} is {got[at]:#04x}, not {wanted[at]:#04x}"


# ---- disks ----

KIB = 1024
SIZE = 2048 * KIB


def disk_byte(disk, at):			# disk_byte() of traffic.c
    return (at * 31 + (at >> 9) * 7 + (at >> 17) + disk * 13 + 5) & 0xFF


class Disk:
    """An image with random contents. `written': traffic.c writes to it. Else it stays as it is."""

    def __init__(self, number, device, where, written, block=512):
        self.number, self.block, self.written = number, block, written
        self.path = where / f"disk{number}.img"
        self.before = random.Random(f"disk {number}").randbytes(SIZE)
        self.path.write_bytes(self.before)
        self.device = device

    def options(self):
        name = f"disk{self.number}"
        drive, _, device = self.device.rpartition(" ")
        if drive == "noflush":			# QEMU reports an error for each flush
            return ["-drive", f"if=none,id={name},driver=blkdebug,image.driver=raw,image.file.driver=file,"
                    f"image.file.filename={self.path},inject-error.0.event=none,inject-error.0.iotype=flush,"
                    "inject-error.0.errno=5", "-device", device.replace("DISK", name)]
        if drive.startswith("bad="):		# QEMU reports an error for this block
            return ["-drive", f"if=none,id={name},driver=blkdebug,image.driver=raw,image.file.driver=file,"
                    f"image.file.filename={self.path},inject-error.0.event=none,inject-error.0.iotype=read,"
                    f"inject-error.0.sector={drive[4:]},inject-error.0.errno=5",
                    "-device", device.replace("DISK", name)]
        # ide-hd and nvme get their block size from the device, which also needs whole blocks.
        size = f",logical_block_size={self.block},physical_block_size={self.block}" if self.block != 512 else ""
        return ["-drive", f"if=none,id={name},format=raw,cache=unsafe,file={self.path}"
                + (",readonly=on" if drive == "readonly" else ""), "-device", device.replace("DISK", name) + size]

    def pieces(self):
        """What traffic.c writes, in blocks: the first and how many"""
        blocks, whole = SIZE // self.block, 64 * KIB // self.block
        return ((0, 1), (blocks - 1, 1), (7, 1), (100, 160 * KIB // self.block + 1), (blocks // 2, whole - 1),
                (blocks // 2 + blocks // 16, whole), (blocks // 2 + blocks // 8, whole + 1))

    def after(self):
        image = bytearray(self.before)
        if self.written:
            for first, count in self.pieces():
                for at in range(first * self.block, (first + count) * self.block):
                    image[at] = disk_byte(self.number, at)
        return bytes(image)

    def check_image(self):
        got, wanted = self.path.read_bytes(), self.after()
        if got != wanted:
            raise Wrong(f"the image of disk {self.number} is wrong: {difference(got, wanted)}")

    def check(self, text):
        """traffic.c has read the whole disk before it wrote anything."""
        line = (f"test: disk {self.number} blocks {SIZE // self.block} of {self.block} "
                f"checksum {zlib.crc32(self.before)}\n")
        if line not in text:
            raise Wrong(f"it did not print {line.strip()!r}")
        self.check_image()

    def check_stage(self, text):
        """kit_check(5) prints a checksum of the first and the last 64 KiB."""
        sum_ = zlib.crc32(self.before[:64 * KIB] + self.before[-64 * KIB:])
        if not re.search(rf"KIT 5 PASS: disk {self.number} \([^)]+\), {SIZE // self.block} blocks of {self.block} "
                         rf"bytes, checksum {sum_:08x}\n", text):
            raise Wrong(f"it did not print the checksum {sum_:08x} of disk {self.number}")
        self.check_image()


class FarDisk(Disk):
    """A disk of more than 2^32 blocks. The file has holes, and takes next to no room."""
    GIB = 2560

    def __init__(self, number, device, where):
        self.number, self.block, self.written, self.device = number, 512, True, device
        self.path = where / f"far{number}.img"
        with open(self.path, "wb") as image:
            image.truncate(self.GIB << 30)

    def check_image(self):
        """Only block 5 behind 2^32 has data. All else is as it was: holes."""
        with open(self.path, "rb") as image:
            image.seek((2 ** 32 + 5) * 512)
            if image.read(512) != bytes(disk_byte(self.number, i) for i in range(512)):
                raise Wrong("the block is not where it must be")
        if self.path.stat().st_blocks * 512 > 1 << 20:
            raise Wrong("there is data in other places, too")


# ---- the network ----

FRAMES = 120					# that the kernel sends first
RETURNED = 200					# that it must return
WINDOW = 16
TYPE, TYPE_END, TYPE_VLAN = 0x88B5, 0x88B6, 0x8100
US = bytes.fromhex("025544490001")
NOBODY = bytes.fromhex("025544490099")


def mac_of(number):
    return bytes.fromhex("5254001234") + bytes([0x56 + number])


def size_of_frame(n):				# size_of_frame() of traffic.c
    return (14, 15, 59, 60, 61, 1514, 1513, 64)[n] if n < 8 else 14 + n * 397 % 1501


class Network:
    """The other end of one card's cable: QEMU's socket network, each frame after its size.
    It waits for the kernel's own frames, then sends its own and gets them back."""

    def __init__(self, number, device, answers=True):
        self.number, self.mac, self.answers = number, mac_of(number), answers
        self.device = device
        # udi_vionet hands over what is for other addresses too, and no frame above 1514.
        self.others, self.tagged = (1, 0) if "virtio" in device else (0, 1)
        self.ours, self.theirs = socket.socketpair()
        self.got, self.over, self.news = [], False, threading.Condition()
        chance = random.Random(f"card {number}")
        self.sent = []
        for n in range(RETURNED):
            size = (60, 1514, 61, 1513)[n] if n < 4 else chance.randint(60, 1514)
            to = b"\xff" * 6 if n % 8 == 1 else self.mac
            self.sent.append(to + US + struct.pack(">H", TYPE) + chance.randbytes(size - 14))
        self.thread = threading.Thread(target=self.play)

    def options(self):
        name = f"net{self.number}"
        return ["-netdev", f"socket,id={name},fd={self.theirs.fileno()}", "-device",
                f"{self.device},netdev={name},mac={self.mac.hex(':')}"]

    def start(self):
        self.theirs.close()			# QEMU has its own copy
        self.thread.start()

    def everything(self):
        frames = list(self.sent)
        # This is for somebody else, so nothing may come back.
        frames.insert(50, NOBODY + US + struct.pack(">H", TYPE) + b"not for you" * 20)
        # As long as a frame can be: the kernel counts it.
        frames.insert(100, self.mac + US + struct.pack(">HHH", TYPE_VLAN, 5, TYPE) + b"tagged" * 250)
        frames.append(self.mac + US + struct.pack(">H", TYPE_END) + bytes(46))
        return frames

    def send(self):
        """At most WINDOW frames wait for their answer. With more than a card has buffers for,
        it drops some, in QEMU as in hardware."""
        try:
            for n, frame in enumerate(self.everything()):
                with self.news:
                    self.news.wait_for(lambda: self.over or n - (len(self.got) - FRAMES) < WINDOW)
                self.ours.sendall(struct.pack(">I", len(frame)) + frame)
        except OSError:
            pass				# the kernel has ended: the comparison will tell

    def play(self):
        waiting = b""
        sender = threading.Thread(target=self.send, daemon=True)
        with self.ours:
            while True:
                try:
                    data = self.ours.recv(65536)
                except ConnectionError:
                    break
                if not data:
                    break
                waiting += data
                while len(waiting) >= 4 and len(waiting) >= 4 + (size := struct.unpack(">I", waiting[:4])[0]):
                    with self.news:
                        self.got.append(waiting[4:4 + size])
                        self.news.notify()
                    waiting = waiting[4 + size:]
                    if len(self.got) == FRAMES and self.answers:
                        sender.start()
        with self.news:
            self.over = True
            self.news.notify()

    def stop(self):
        self.thread.join()

    def wanted(self):
        for n in range(FRAMES):
            yield b"\xff" * 6 + self.mac + struct.pack(">H", TYPE) + \
                bytes((n * 17 + i * 3 + (i >> 8)) & 0xFF for i in range(14, size_of_frame(n)))
        for frame in self.sent:
            yield US + self.mac + frame[12:14] + bytes(b ^ 0xFF for b in frame[14:])

    def check(self, text):
        """Each frame, in order. A card may fill up a small frame with zeros."""
        wanted = list(self.wanted())
        for n, (got, right) in enumerate(zip(self.got, wanted)):
            if got != right and got != right.ljust(60, b"\0"):
                raise Wrong(f"frame {n} of card {self.number} is wrong: {difference(got, right)}")
        if len(self.got) != len(wanted):
            raise Wrong(f"card {self.number} sent {len(self.got)} frames, not {len(wanted)}")
        line = f"test: card {self.number} sent {FRAMES} returned {RETURNED} for others {self.others} tagged {self.tagged}\n"
        if line not in text:
            raise Wrong(f"it did not print {line.strip()!r}")


class Flood(Network):
    """Sends far more frames at once than the card has buffers for, while the kernel is away. Some
    may be lost. But then the card must go on: it gets a question until it answers one, and after
    that each question must have its answer."""
    ROUNDS, AT_ONCE, QUESTIONS = 8, 300, 5
    TYPE_FLOOD, TYPE_AWAY = 0x88B7, 0x88B8

    def __init__(self, number, device):
        super().__init__(number, device)
        self.wrong, self.waiting, self.asked, self.tries = None, b"", {}, []
        self.chance = random.Random(f"flood {device}")

    def put(self, kind, data):
        frame = self.mac + US + struct.pack(">H", kind) + data
        self.ours.sendall(struct.pack(">I", len(frame)) + frame)

    def answer(self, limit):
        """The next frame of the kernel, or None if none came in so many seconds"""
        end = time.monotonic() + limit
        while len(self.waiting) < 4 or len(self.waiting) < 4 + struct.unpack(">I", self.waiting[:4])[0]:
            left = end - time.monotonic()
            if left <= 0 or not select.select([self.ours], [], [], left)[0]:
                return None
            data = self.ours.recv(65536)
            if not data:
                raise Wrong("the kernel ended before the network did")
            self.waiting += data
        size = 4 + struct.unpack(">I", self.waiting[:4])[0]
        frame, self.waiting = self.waiting[4:size], self.waiting[size:]
        return frame

    def ask(self, limit):
        """One question. Is it answered within so many seconds?"""
        data = self.chance.randbytes(self.chance.randint(46, 1500))
        self.put(TYPE, data)
        wanted = US + self.mac + struct.pack(">H", TYPE) + bytes(b ^ 0xFF for b in data)
        self.asked[wanted] = True
        while (got := self.answer(limit)) != wanted:
            if got is None:
                return False
            if got not in self.asked:		# else a late answer to an earlier one
                raise Wrong(f"card {self.number} sent a frame that nobody asked for: {got[:20].hex()}")
        return True

    def play(self):
        number = 0
        with self.ours:
            try:
                if self.answer(30) is None:
                    raise Wrong("the kernel did not begin")
                for turn in range(self.ROUNDS):
                    self.put(self.TYPE_AWAY, bytes(46))
                    for _ in range(self.AT_ONCE):
                        number += 1
                        size = 46 + number * 397 % 1455
                        self.put(self.TYPE_FLOOD, struct.pack(">H", number) +
                                 bytes((number * 17 + i * 3) & 0xFF for i in range(16, 14 + size)))
                    end, tries = time.monotonic() + 15, 1
                    while not self.ask(0.5):
                        tries += 1
                        if time.monotonic() > end:
                            raise Wrong(f"card {self.number} receives nothing any more after flood {turn + 1}")
                    self.tries.append(tries)
                    for n in range(self.QUESTIONS):
                        if not self.ask(5):
                            raise Wrong(f"question {n + 1} after flood {turn + 1} was lost, and nothing else was sent")
                self.put(TYPE_END, bytes(46))
                while self.ours.recv(65536):
                    pass
            except ConnectionError:
                self.wrong = self.wrong or "the kernel ended before the network did"
            except Wrong as wrong:
                self.wrong = str(wrong)

    def check(self, text):
        if self.wrong:
            raise Wrong(self.wrong)
        sent, came = self.ROUNDS * self.AT_ONCE, number_of(text, "of the flood came")
        # The buffers that were free when it began, at the least
        if not self.ROUNDS * 16 <= came <= sent:
            raise Wrong(f"{came} of {sent} frames came")
        return f"{came} of {sent} frames came, answers at try {self.tries}"


# ---- QEMU's own network, for stage 6 ----

class UserNetwork:
    """-netdev user, with a record of all frames that QEMU writes itself"""

    def __init__(self, number, device, where):
        self.number, self.mac, self.device = number, mac_of(number), device
        self.path = where / f"net{number}.pcap"

    def options(self):
        name = f"net{self.number}"
        return ["-netdev", f"user,id={name},restrict=on", "-object",
                f"filter-dump,id=dump{self.number},netdev={name},file={self.path}", "-device",
                f"{self.device},netdev={name},mac={self.mac.hex(':')}"]

    def start(self):
        pass

    def stop(self):
        pass

    def frames(self):
        data, at = self.path.read_bytes(), 24
        while at < len(data):
            size = struct.unpack("<I", data[at + 8:at + 12])[0]
            yield data[at + 16:at + 16 + size]
            at += 16 + size

    def check(self, text):
        frames = list(self.frames())
        question = b"\xff" * 6 + self.mac + bytes.fromhex("0806 0001 0800 0604 0001") + self.mac + \
            bytes([10, 0, 2, 15]) + bytes(6) + bytes([10, 0, 2, 2])
        if question.ljust(60, b"\0") not in frames:
            raise Wrong("the question was not on the network as it must be")
        answers = [f for f in frames if f[:6] == self.mac and f[12:14] == b"\x08\x06" and f[20:22] == b"\0\2"]
        if not answers:
            raise Wrong("QEMU did not answer")
        line = f"KIT 6 PASS: card 0 (udi_em) {self.mac.hex(':')}, 10.0.2.2 is at {answers[0][22:28].hex(':')}\n"
        if line not in text:
            raise Wrong(f"it did not print {line.strip()!r}")
