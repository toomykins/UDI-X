#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/gus/wave_check.py -- check QEMU's WAV file.

    wave_check.py FILE plain|moved [sample|frame]

See ../common/pcm_wave.py for the third argument. A GF1 voice reads the card's
memory at any rate, with 9 fractional bits of the address, and interpolates. The
volume is 4 bits of exponent and 8 of mantissa. All this is computed here in the
same integers, so there is no tolerance.

QEMU's card puts the right side into the first channel of the file. Its mixer
code calls that one "right", but the first channel is the left one.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "common"))
from pcm_wave import PERIOD, Wave, die, noise, noise8, run  # noqa: E402

FULL = 0xFFF
MANTISSA = 255, 175, 106, 48        # 0, -1.5, -3 and -4.5 dB


def volume(steps):
    """The register's upper 12 bits for so many steps of -1.5 dB."""
    return (15 - steps // 4) << 8 | MANTISSA[steps % 4]


class Card(Wave):
    def voice(self, sample, vol):
        """A function of the address in 1/512 frames."""
        gain = ((vol & 0xFF) + 256 << (vol >> 8)) // 512

        def value(at):
            frame, part = at >> 9, at & 511
            a, b = (sample(f) * gain >> 16 for f in (frame, frame + 1))
            v = (a * (512 - part) >> 9) + (b * part >> 9)
            return v * 15 >> 4      # panned to one side
        return value

    def play(self, name, count, source, seed, rate=44100, channels=2, first=0,
             ring=8 * PERIOD, vol=(FULL, FULL)):
        """count frames of a signal. The address goes back to exactly the start at
        the end of the ring, and the fraction is lost."""
        step = (rate * 512 + 22050) // 44100

        def side(c):
            def sample(f):
                return source(seed, first + f, min(c, channels - 1)) if f < count else 0
            return self.voice(sample, vol[c]) if vol[c] else lambda at: 0
        left, right = side(0), side(1)

        want, base, at = [], 0, 0
        while base + (at >> 9) < count:
            want.append((right(base * 512 + at), left(base * 512 + at)))
            at += step
            if at >= ring * 512:
                base, at = base + ring, 0
        # Small samples are rounded to nothing.
        lead = next(i for i, w in enumerate(want) if w != (0, 0))
        while want[-1] == (0, 0):
            want.pop()
        if self.pos < lead:
            die(f"{name}: the file starts too late")
        self.pos -= lead
        self.compare(name, len(want), lambda i: ((want[i][0], 0), (want[i][1], 0)))


def plain(w):
    for name, seed, count, source, rate, channels, ring in (
            ("S16 stereo", 1, 30001, noise, 44100, 2, 8192),
            ("U8 stereo", 3, 15001, noise8, 44100, 2, 8192),
            ("S16 mono", 2, 15001, noise, 44100, 1, 8192),
            ("U8 mono", 4, 15001, noise8, 44100, 1, 8192),
            ("7 periods of 1000 frames", 5, 35001, noise, 44100, 2, 7000),
            ("2 periods of 512 frames", 10, 30001, noise, 44100, 2, 1024),
            ("5 periods of 800 bytes", 6, 20001, noise8, 44100, 1, 4000),
            ("48000 Hz", 13, 30001, noise, 48000, 2, 8192),
            ("32000 Hz", 14, 12001, noise8, 32000, 2, 8192),
            ("22050 Hz", 15, 12001, noise, 22050, 2, 4096),
            ("16000 Hz", 16, 8001, noise, 16000, 1, 4096),
            ("11025 Hz", 17, 6001, noise, 11025, 2, 2048),
            ("8000 Hz", 18, 6001, noise8, 8000, 1, 2048),
            ("5000 Hz", 19, 4001, noise, 5000, 2, 2048)):
        w.silence()
        w.play(name, count, source, seed, rate, channels, ring=ring)
    w.silence()
    w.play("at -7.5 and -1.5 dB", 10001, noise, 20, vol=(volume(5), volume(1)))
    w.silence()
    w.play("with the right side muted", 10001, noise, 21, vol=(FULL, 0))

    # Three periods, silence for the ones that came too late, and the rest.
    w.silence()
    w.play("before the underrun", 3 * PERIOD, noise, 9)
    gap = w.silence()
    if gap < PERIOD or gap % PERIOD:
        die(f"underrun: {gap} silent frames, not a number of periods")
    w.play("after the underrun", 5 * PERIOD, noise, 9, first=3 * PERIOD)
    print(f"wave: underrun: {gap} silent frames")

    for name, seed, count, source in (
            ("without interrupts", 7, 20001, noise),
            ("with interrupts again", 8, 20001, noise8),
            ("after a stopped voice", 11, 4 * PERIOD + 1, noise8),
            ("after a voice elsewhere", 12, 4 * PERIOD + 1, noise)):
        w.silence()
        w.play(name, count, source, seed)


def moved(w):
    w.silence()
    w.play("S16 stereo", 30001, noise, 1, vol=(FULL, volume(0)))
    for _ in range(3):              # twice with the driver loaded again
        w.silence()
        w.play("U8 stereo", 15001, noise8, 3)


run(Card, {"plain": plain, "moved": moved}, *sys.argv[1:])
