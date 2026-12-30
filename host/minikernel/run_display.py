#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Boot a display group and compare every scanned-out pixel over QMP (kernel/display.c)."""

from pathlib import Path
import re
import subprocess
import sys
import time

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))  # python3 -I leaves it out
from run_qmp import boot, command, wait_for  # noqa: E402

DISPLAY = "display0"
WRONG_PIXEL = (321, 123)

# What the guest shows, in order: width, height, format, description, seed.
VIOGPU_FRAMES = (
    (640, 480, "XRGB8888", "flushed", 0),
    (640, 480, "XRGB8888", "wrong pixel", 0),
    (640, 480, "XRGB8888", "repaired", 0),
    (640, 480, "XRGB8888", "off", None),
    (640, 480, "XRGB8888", "relit", 0),
)
FRAMES = (
    (640, 480, "XRGB8888", "flushed", 0),
    (640, 480, "XRGB8888", "wrong pixel", 0),
    (640, 480, "XRGB8888", "repaired", 0),
    (800, 600, "RGB565", "flushed", 1),
    (1024, 768, "XRGB8888", "mapped", 2),
    (1024, 768, "XRGB8888", "flipped", 3),
)

# group: display device, guest checks, drivers that must bind once each, frames.
# No option ROM: only the UDI driver may set a mode.
GROUPS = {
    "bochs": ("bochs-display,romfile=", 9,
              ("bochsfb", "displaymap", "vioinput", "inputmap"), FRAMES),
    "viogpu": ("virtio-gpu-pci,romfile=", 9,
               ("viogpu", "displaymap", "vioinput", "inputmap"), VIOGPU_FRAMES),
}


def pattern(width, height, fmt, seed):
    """The frame as 8-bit RGB; pixel() in kernel/display.c."""
    out = bytearray()
    for y in range(height):
        for x in range(width):
            h = ((y << 16 | x) + seed * 0x9E3779B9) * 2654435761 & 0xFFFFFFFF
            h ^= h >> 15
            h = h * 2246822507 & 0xFFFFFFFF
            h ^= h >> 13
            if fmt == "RGB565":
                r, g, b = h >> 11 & 31, h >> 5 & 63, h & 31
                out += bytes((r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2))
            else:
                out += bytes((h >> 16 & 255, h >> 8 & 255, h & 255))
    return bytes(out)


def screendump(vm, path):
    """One dump of head 0 of our device, by ID: (width, height, RGB bytes)."""
    path.unlink(missing_ok=True)
    command(vm, "screendump", filename=str(path), device=DISPLAY, head=0)
    data = path.read_bytes()
    header = re.match(rb"P6\s+(\d+)\s+(\d+)\s+255\s", data)
    if not header:
        raise RuntimeError(f"{path} is not an 8-bit PPM")
    width, height = map(int, header.groups())
    pixels = data[header.end():]
    if len(pixels) != width * height * 3:
        raise RuntimeError(f"{path} is truncated")
    return width, height, pixels


def differences(got, want, width):
    return [(i // 3 % width, i // 3 // width) for i in range(0, len(want), 3)
            if got[i:i + 3] != want[i:i + 3]]


def check_off(vm, path):
    """The scanout is disabled: QEMU shows a line of text on black instead."""
    end = time.monotonic() + 5
    while True:
        pixels = screendump(vm, path)[2]
        if pixels.count(0) >= len(pixels) * 9 // 10:
            return
        if time.monotonic() >= end:
            raise RuntimeError("off: the display still shows a picture")
        time.sleep(0.05)


def check_frame(vm, path, frame):
    width, height, fmt, what, seed = frame
    want = pattern(width, height, fmt, seed)
    if what == "wrong pixel":
        # Exactly the low bit of red of one pixel, or the comparison is worthless.
        x, y = WRONG_PIXEL
        at = 3 * (y * width + x)
        clean, want = want, want[:at] + bytes((want[at] ^ 1,)) + want[at + 1:]
    # The display may not have refreshed since the guest drew.
    end = time.monotonic() + 5
    while True:
        got_width, got_height, got = screendump(vm, path)
        if (got_width, got_height) == (width, height) and got == want:
            break
        if time.monotonic() >= end:
            if (got_width, got_height) != (width, height):
                raise RuntimeError(f"{what}: {got_width}x{got_height}, expected {width}x{height}")
            bad = differences(got, want, width)
            raise RuntimeError(f"{what}: {len(bad)} wrong pixels, first at {bad[0]}")
        time.sleep(0.05)
    if what == "wrong pixel" and differences(got, clean, width) != [WRONG_PIXEL]:
        raise RuntimeError("the wrong pixel was not detected")


def exercise(vm, log, group):
    for n, frame in enumerate(GROUPS[group][3]):
        width, height, fmt, what, _ = frame
        wait_for(vm, log, f"{group.upper()} FRAME {n} {width}x{height} {fmt} {what}")
        path = log.with_name(f"frame{n}.ppm")
        if what == "off":
            check_off(vm, path)
            print(f"PASS: host: frame {n} (off): the display is blank", flush=True)
        else:
            check_frame(vm, path, frame)
            verdict = f"only pixel {WRONG_PIXEL} differs" if what == "wrong pixel" else "all match"
            print(f"PASS: host: frame {n} ({what}): {width}x{height} {fmt}, "
                  f"{width * height} pixels compared, {verdict}", flush=True)
        # Separate commands: press and release are separate reports.
        for down in (True, False):
            command(vm, "input-send-event", events=[
                {"type": "key", "data": {"down": down,
                                         "key": {"type": "qcode", "data": "abcdef"[n]}}}])


def main():
    group, directory, success, *args = sys.argv[1:]
    device, passed, drivers, frames = GROUPS[group]
    log = Path(directory) / "boot.log"
    args += ["-vga", "none", "-device", f"{device},id={DISPLAY}", "-device", "virtio-keyboard-pci"]
    boot(args, log, success, f"MK {group.upper()} RESULT: {passed} passed, 0 failed",
         exercise, group)
    report = log.read_text(errors="replace")
    for driver in drivers:
        count = len(re.findall(rf"^udi: bound {driver} +#\d+", report, re.M))
        if count != 1:
            raise RuntimeError(f"{count} of 1 expected bindings for {driver}")
    print(f"RUN-QEMU {group}: PASS ({len(frames)} frames compared)")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
        sys.exit(f"FAIL: {exc}")
