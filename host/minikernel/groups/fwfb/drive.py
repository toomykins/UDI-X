# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the display's screendumps with an independent copy of the picture."""

from pathlib import Path
import re
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bochs-vga"))
from scene import drive as draw_along  # noqa: E402


def screendump(guest, device):
    """guest.screendump() for any width. QEMU 8.2.2 pads each line of a PPM file
    to a multiple of four bytes, which the format does not have."""
    path = guest.run / "screen.ppm"
    guest.command("screendump", filename=str(path), device=device, head=0)
    data = path.read_bytes()
    header = re.match(rb"P6\n(\d+) (\d+)\n255\n", data)
    guest.require(header, "not an 8-bit PPM")
    width, height = map(int, header.groups())
    row, line = width * 3, (width * 3 + 3) & ~3
    guest.require(len(data) == header.end() + line * height, "the PPM file has another size")
    return width, height, b"".join(data[at:at + row]
                                   for at in range(header.end(), len(data), line))


def wrong_pixels(screen):
    """How many, once the screen has had time to refresh"""
    time.sleep(0.5)
    found = screen.differences()
    screen.guest.require(isinstance(found, list), f"{screen.name}: {found}")
    return len(found)


def slanted(screen):
    """Each line starts a pixel further left than it should, so nearly all are wrong."""
    n, size = wrong_pixels(screen), screen.width * screen.height
    screen.guest.require(n > size * 0.95, f"only {n} of {size} pixels are wrong")
    screen.guest.passed(f"{screen.name}: {n} of {size} pixels are wrong")


def spoiled(screen):
    """Another driver has drawn over the picture."""
    n = wrong_pixels(screen)
    screen.guest.require(n > 5000, f"only {n} pixels are wrong")
    screen.guest.passed(f"{screen.name}: {n} pixels are wrong")


def usb_picture(width, height, panel):
    """The same picture as pc.c's, as RGB bytes"""
    source = (Path(__file__).resolve().parent / "font.h").read_text(encoding="ascii")
    font = {c[-1]: [int(row, 16) for row in rows.split(",")]
            for c, rows in re.findall(r"\{ '(\\?.)', \{ ([^}]*) \}", source)}
    scale = max(1, min(width // 480, height // 200))
    cols, rows = 64, 16
    left, top = (width - cols * 6 * scale) // 2, (height - rows * 10 * scale) // 2
    white, black, back = b"\xff\xff\xff", b"\0\0\0", b"\x20\x20\x40"
    bars = [white, b"\xff\xff\0", b"\0\xff\xff", b"\0\xff\0", b"\xff\0\xff", b"\xff\0\0",
            b"\0\0\xff", black]
    out = []
    for y in range(height):
        if y in (0, height - 1):
            out.append(white * width)
            continue
        if y < height // 5:
            line = [bars[x * 8 // width] for x in range(width)]
        elif y >= height - height // 5:
            kind = (y - (height - height // 5)) * 4 // (height // 5 + 1)
            line = [bytes(level if kind in (i, 3) else 0 for i in range(3))
                    for level in (x * 256 // width for x in range(width))]
        else:
            line = [white if (x + y) & 1 else black for x in range(width)]
        row, dots = divmod((y - top) // scale, 10)
        if top <= y < top + rows * 10 * scale:
            cells = []
            for char in f" {panel.get(row, '')}".ljust(cols)[:cols].upper():
                bits = font[char][dots - 1] if 1 <= dots <= 7 else 0
                for x in range(6):
                    cells += [white if x < 5 and bits >> (4 - x) & 1 else back] * scale
            line[left:left + len(cells)] = cells
        line[0] = line[-1] = white
        out.append(b"".join(line))
    return b"".join(out)


def drive_usb(guest):
    """Nobody answers the guest here, as on a real PC. It halts with its last picture."""
    panel = {}
    while line := guest.wait_for(r"PANEL: (\d+) (.*)|MK GROUP RESULT.*", 60).groups():
        if line[0] is None:
            break
        panel[int(line[0])] = line[1]
    guest.require(len(panel) == 10, f"{len(panel)} lines of text")
    time.sleep(1)
    width, height, got = screendump(guest, "fb")
    want = usb_picture(width, height, panel)
    wrong = sum(got[i:i + 3] != want[i:i + 3] for i in range(0, len(want), 3))
    guest.require(wrong == 0, f"{wrong} of {width * height} pixels are wrong")
    guest.passed(f"{width}x{height}: every pixel of the picture and its text is right")
    drives = {drive["device"] or drive["node-name"]: drive["stats"]
              for drive in guest.command("query-blockstats")}
    for name in ("boot", "other"):
        guest.require(drives[name]["wr_operations"] == 0, f"{name}: written to")
        guest.require(name != "boot" or drives[name]["rd_operations"], "boot: never read")
    guest.passed("nothing was written to either drive")
    guest.command("quit")


def drive(guest):
    if guest.variant == "usb":
        drive_usb(guest)
        return
    guest.screendump = lambda device: screendump(guest, device)
    try:
        draw_along(guest, {"slanted": slanted, "spoiled": spoiled})
    except RuntimeError as error:
        # The last check of this variant has to fail. run.sh looks at the rest.
        if guest.variant != "fault" or "words outside the picture" not in str(error):
            raise
        guest.wait_for("MK GROUP RESULT.*")
