# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's half of the ati-vga test: its own video memory and its own scanout.

The guest prints "DRAW: ..." for whatever should now be in the memory or on the
screen, and asks with "HOST: ...". Every answer compares all pixels of a
screendump, all of the device's memory, or registers, with what is computed here.

"drive.py edid FILE" writes the monitor of the "bare" boot on AArch64.
"""

from array import array
import sys
import time

PERIOD = 65521      # of the test data: prime, so no two lines or banks are alike

# VESA DMT, 60 Hz: clock in kHz, horizontal and vertical timing, sync signs
DMT = (
    (25175, 640, 656, 752, 800, 480, 490, 492, 525, "--"),
    (40000, 800, 840, 968, 1056, 600, 601, 605, 628, "++"),
    (65000, 1024, 1048, 1184, 1344, 768, 771, 777, 806, "--"),
    (74250, 1280, 1390, 1430, 1650, 720, 725, 730, 750, "++"),
    (83500, 1280, 1352, 1480, 1680, 800, 803, 809, 831, "-+"),
    (108000, 1280, 1328, 1440, 1688, 1024, 1025, 1028, 1066, "++"),
    (106500, 1440, 1520, 1672, 1904, 900, 903, 909, 934, "-+"),
    (162000, 1600, 1664, 1856, 2160, 1200, 1201, 1204, 1250, "++"),
    (148500, 1920, 2008, 2052, 2200, 1080, 1084, 1089, 1125, "++"),
)
# The monitor of our own: its two modes are not in the list above.
OWN = ((121750, 1400, 1488, 1632, 1864, 1050, 1053, 1057, 1089, "-+"),
       (108000, 1152, 1216, 1344, 1600, 864, 865, 868, 900, "++"))
OWN_SIZE = (410, 307)


# ---- EDID ----

def detailed(mode, size):
    clock, ha, hs, he, ht, va, vs, ve, vt, signs = mode
    hb, vb, ho, hw, vo, vw = ht - ha, vt - va, hs - ha, he - hs, vs - va, ve - vs
    return bytes((clock // 10 & 255, clock // 10 >> 8, ha & 255, hb & 255, ha >> 8 << 4 | hb >> 8,
                  va & 255, vb & 255, va >> 8 << 4 | vb >> 8, ho & 255, hw & 255,
                  (vo & 15) << 4 | vw & 15, ho >> 8 << 6 | hw >> 8 << 4 | vo >> 4 << 2 | vw >> 4,
                  size[0] & 255, size[1] & 255, size[0] >> 8 << 4 | size[1] >> 8, 0, 0,
                  0x18 | (signs[0] == "+") << 1 | (signs[1] == "+") << 2))


def own_edid():
    edid = bytearray(bytes.fromhex("00ffffffffffff00") + bytes((0x55, 0xC9, 0x34, 0x12)))
    edid += bytes((1, 0, 0, 0, 1, 36, 1, 3, 0x08, OWN_SIZE[0] // 10, OWN_SIZE[1] // 10, 120, 0x0A))
    edid += bytes(10) + bytes((0x21, 0x08, 0)) + b"\x01\x01" * 8  # 640x480, 800x600, 1024x768
    for mode in OWN:
        edid += detailed(mode, OWN_SIZE)
    edid += bytes((0, 0, 0, 0xFC, 0)) + b"UDI-X test\n  "
    edid += bytes((0, 0, 0, 0x10)) + bytes(14)
    edid += b"\0"
    edid.append(-sum(edid) & 255)
    assert len(edid) == 128
    return bytes(edid)


def edid_modes(edid):
    """The detailed timings, then the known established and standard ones."""
    out = []
    for at in range(54, 126, 18):
        d = edid[at:at + 18]
        if d[0] or d[1]:
            ha, hb = d[2] | (d[4] & 0xF0) << 4, d[3] | (d[4] & 15) << 8
            va, vb = d[5] | (d[7] & 0xF0) << 4, d[6] | (d[7] & 15) << 8
            hs, hw = ha + (d[8] | (d[11] >> 6) << 8), d[9] | (d[11] >> 4 & 3) << 8
            vs, vw = va + (d[10] >> 4 | (d[11] >> 2 & 3) << 4), d[10] & 15 | (d[11] & 3) << 4
            separate = d[17] & 0x18 == 0x18
            signs = "".join("+" if separate and d[17] & bit else "-" for bit in (2, 4))
            out.append(((d[0] | d[1] << 8) * 10, ha, hs, hs + hw, ha + hb,
                        va, vs, vs + vw, va + vb, signs))
    known = {(mode[1], mode[5]): mode for mode in DMT}
    sizes = [size for byte, bit, size in ((35, 0x20, (640, 480)), (35, 1, (800, 600)),
                                          (36, 8, (1024, 768))) if edid[byte] & bit]
    for at in range(38, 54, 2):
        if edid[at] > 1 and edid[at + 1] & 63 == 0:     # 60 Hz
            width = (edid[at] + 31) * 8
            num, den = ((10, 16), (3, 4), (4, 5), (9, 16))[edid[at + 1] >> 6]
            sizes.append((width, width * num // den))
    return out + [known[size] for size in sizes if size in known]


def expected_modes(edid, vram):
    out, seen = [], set()
    for mode in edid_modes(edid) + list(DMT) if edid else [DMT[2]] + list(DMT):
        width, height = mode[1], mode[5]
        rate = round(mode[0] * 1000 / mode[4] / mode[8])
        if width % 8 or max(width, height) > 2048 or (width, height, rate) in seen \
                or (width * 4 + 63) // 64 * 64 * height > vram:
            continue
        seen.add((width, height, rate))
        out.append(mode)
    return out


# ---- pixels ----

def rgb(line, size):
    """A line of little-endian XRGB8888 or RGB565 as QEMU writes it to a PPM file."""
    out = bytearray(len(line) // size * 3)
    if size == 4:
        out[0::3], out[1::3], out[2::3] = line[2::4], line[1::4], line[0::4]
        return out
    words = array("H", bytes(line))
    if sys.byteorder == "big":
        words.byteswap()
    out[0::3] = bytes(p >> 8 & 0xF8 | p >> 13 for p in words)
    out[1::3] = bytes(p >> 3 & 0xFC | p >> 9 & 3 for p in words)
    out[2::3] = bytes(p << 3 & 0xF8 | p >> 2 & 7 for p in words)
    return out


class Card:
    tiles = {}

    def __init__(self, guest, name):
        self.guest, self.name = guest, name
        self.device = self.base = self.regs = 0
        self.memory = bytearray()
        self.start = self.width = self.height = self.size = self.pitch = self.level = 0
        self.wrong = None
        self.since = 0.0
        self.edid_bytes, self.modes, self.mm = b"", [], None

    def data(self, seed, count):
        """The guest's test data: PERIOD bytes of its pattern, repeated."""
        tile = self.tiles.setdefault(seed, self.guest.pattern(seed, 0, PERIOD))
        return (tile * (count // PERIOD + 1))[:count]

    # ---- DRAW ----

    def draw_card(self, device, base, size, regs):
        self.device, self.base, self.regs = device, base, regs
        self.memory = bytearray(size)

    def draw_edid(self, *some):
        self.edid_bytes += bytes(some)

    def draw_listed(self, ha, hs, he, ht, va, vs, ve, vt, clock, flags):
        signs = {1: "+", 2: "-"}[flags & 3] + {4: "+", 8: "-"}[flags & 12]
        self.modes.append((clock, ha, hs, he, ht, va, vs, ve, vt, signs))
        first = len(self.modes) == 1
        self.guest.require(flags & ~15 == (0x100 if first else 0), f"flags {flags:#x}")

    def draw_millimetres(self, width, height):
        self.mm = (width, height)

    def draw_fill(self, seed):
        self.memory[:] = self.data(seed, len(self.memory))

    def draw_mode(self, width, height, size, pitch, start):
        self.width, self.height, self.size, self.pitch = width, height, size, pitch
        self.start, self.level = start, 0

    def draw_flip(self, start):
        self.start = start

    def draw_dpms(self, level):
        self.level = level

    def draw_rect(self, x, y, width, height, seed, skip):
        """Rows of data(seed) from byte skip on, at x, y of the screen."""
        row = width * self.size
        data = self.data(seed, skip + row * height)[skip:]
        for n in range(height):
            at = self.start + (y + n) * self.pitch + x * self.size
            self.memory[at:at + row] = data[n * row:(n + 1) * row]

    def draw_mark(self, x, y):
        self.wrong = (x, y)

    # ---- HOST ----

    def differences(self):
        width, height, got = self.guest.screendump(self.name)
        if (width, height) != (self.width, self.height):
            return f"{width}x{height} instead of {self.width}x{self.height}"
        want = bytearray()
        for y in range(height):
            at = self.start + y * self.pitch
            want += rgb(self.memory[at:at + width * self.size], self.size)
        if got == want:
            return []
        return [(i // 3 % width, i // 3 // width) for i in range(0, len(want), 3)
                if got[i:i + 3] != want[i:i + 3]]

    def expect(self, wanted, text):
        found = self.differences()
        if found != wanted:
            if isinstance(found, list):
                found = f"{len(found)} wrong pixels, first {found[:3]}"
            raise RuntimeError(f"{text}: {found}")
        self.guest.passed(f"{self.name} {self.width}x{self.height}, {8 * self.size} bits, "
                          f"from byte {self.start}: {text}")

    def host_shows(self):
        self.expect([], "every pixel is right")

    def host_differs(self):
        self.expect([self.wrong], f"only pixel {self.wrong} is wrong")

    def host_dark(self):
        """Black, and no hsync for levels 1 and 3, no vsync for 2 and 3."""
        width, height, got = self.guest.screendump(self.name)
        self.guest.require(not any(got), f"{width}x{height}: the screen is not black")
        sync = self.guest.words(self.regs + 0x54)[0] >> 8 & 7
        self.guest.require(sync == self.level, f"DPMS {self.level}: CRTC_EXT_CNTL has {sync}")
        self.guest.passed(f"{width}x{height}: the screen is black, sync signals off: {sync}")

    def host_registers(self):
        """The CRTC, which QEMU mostly ignores, against the VESA timings."""
        for mode in self.modes:
            if (mode[1], mode[5]) == (self.width, self.height):
                break
        _, ha, hs, he, ht, va, vs, ve, vt, signs = mode
        chars = self.pitch // self.size // 8
        want = {
            0x040: 0,
            0x050: 0x03000000 | (6 if self.size == 4 else 4) << 8,
            0x200: (ha // 8 - 1) << 16 | ht // 8 - 1,
            0x204: hs - 8 | (he - hs + 7) // 8 << 16 | (signs[0] == "-") << 23,
            0x208: (va - 1) << 16 | vt - 1,
            0x20C: vs - 1 | (ve - vs) << 16 | (signs[1] == "-") << 23,
            0x224: self.start,
            0x228: 0,
            0x22C: chars << 16 | chars,
        }
        for reg, value in want.items():
            got = self.guest.words(self.regs + reg)[0]
            self.guest.require(got == value, f"register {reg:03x} is {got:08x}, not {value:08x}")
        self.guest.passed(f"{ha}x{va}: {len(want)} registers hold its timing")

    def host_unspoilt(self):
        got = self.guest.memory(self.base, len(self.memory))
        if got != self.memory:
            wrong = [i for i in range(len(got)) if got[i] != self.memory[i]]
            raise RuntimeError(f"{len(wrong)} wrong bytes in the video memory, "
                               f"first at {wrong[0]:#x}")
        self.guest.passed(f"all {len(got)} bytes of the video memory are right")

    def host_text(self):
        """The firmware's text screen, with something on it."""
        width, height, got = self.guest.screendump(self.name)
        lit = len(got) - got.count(0)
        self.guest.require((width, height) == (720, 400) and 0 < lit < len(got) // 4,
                           f"{width}x{height}, {lit} bytes lit: not a text screen")
        self.guest.passed("a VGA text screen")

    def host_clock(self):
        self.since = time.monotonic()

    def host_blanks(self):
        """31 blanks since then. The first comes at once, and QEMU makes 60 a
        second. A busy machine can only make them slower."""
        ms = round((time.monotonic() - self.since) * 1000)
        self.guest.require(ms >= 495, f"31 vertical blanks in {ms} ms")
        self.guest.passed(f"31 vertical blanks took {ms} ms")

    def host_noedid(self):
        self.compare_modes(b"", (0, 0))

    def host_edid(self):
        """The driver's EDID against the file that the EEPROM has, or against
        bochs-display, which shows the same monitor in plain memory. That one
        has an extension block, so the last two bytes differ."""
        edid = self.edid_bytes
        file = self.guest.run / "edid.img"
        if file.exists():
            self.guest.require(edid == file.read_bytes()[:128], "not the EEPROM's EDID")
            source = "the EEPROM"
        else:
            bar = int(self.guest.reference[1], 16)
            words = self.guest.words(bar, 32)
            same = b"".join(word.to_bytes(4, "little") for word in words)
            self.guest.require(edid[:126] == same[:126], f"not QEMU's EDID, {same.hex()}")
            source = "bochs-display"
        self.guest.require(len(edid) == 128 and sum(edid) % 256 == 0, "EDID checksum")
        size = (edid[66] | edid[68] >> 4 << 8, edid[67] | (edid[68] & 15) << 8)
        self.guest.passed(f"the EDID is that of {source}")
        self.compare_modes(edid, size)

    def compare_modes(self, edid, size):
        want = expected_modes(edid, len(self.memory))
        self.guest.require(self.modes == want, f"modes {self.modes}, not {want}")
        self.guest.require(self.mm == size, f"{self.mm} mm, not {size}")
        self.guest.passed(f"{len(want)} modes follow from it, {size[0]}x{size[1]} mm")


def drive(guest):
    # The reference comes before the cards on the bus.
    guest.reference = guest.wait_for(r"pci 00:0f\.0 1234:1111 .* bar2 mem ([0-9a-f]+)\+1000.*")
    cards = {name: Card(guest, name) for name in ("screen", "other")}
    card = cards["screen"]
    while line := guest.wait_for(r"(DRAW|HOST): (\w+)(.*)|MK GROUP RESULT.*", 60):
        if not line[1]:
            return
        if line[2] == "use":
            card = cards[line[3].strip()]
            continue
        getattr(card, line[1].lower() + "_" + line[2])(*map(int, line[3].split()))
        if line[1] == "HOST":
            guest.answer()


if __name__ == "__main__":
    with open(sys.argv[2], "wb") as image:
        image.write(own_edid() + bytes(384))
