#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/cs4231/wave_check.py -- check QEMU's WAV file.

    wave_check.py FILE plain|moved [sample|frame]

See ../common/pcm_wave.py for the third argument.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "common"))
from pcm_wave import PERIOD, RATE, Wave, die, noise, noise8, run, triangle  # noqa: E402

SILENT8 = 256                       # QEMU takes 0x7F, not 0x80, for the middle
BUFFER = 2048                       # frames, more than QEMU keeps


class Codec(Wave):
    SILENT = (0, 0), (SILENT8, SILENT8)     # those of 8-bit streams included
    after8 = False                  # was the last stream one with 8 bits?

    def exact(self, name, count, source, seed, first=0, channels=2):
        """Without any tolerance. A mono signal goes to both sides. A stream leaves
        its last frames, silent ones here, in QEMU's buffer, and QEMU adds the next
        stream to them. After one with 8 bits, some frames are one step higher."""
        base = SILENT8 if source is noise8 else 0

        def signal(i):
            return tuple(source(seed, first + i, c) + base for c in (0, channels - 1))

        raised = 0
        while self.after8 and raised < min(count, BUFFER) and self.pos + raised < len(self.left):
            left, right = signal(raised)
            i = self.pos + raised
            if (self.left[i], self.right[i]) != (left + SILENT8, right + SILENT8):
                break
            raised += 1
        self.after8 = source is noise8

        def want(i):
            left, right = signal(i)
            up = SILENT8 if i < raised else 0
            return (left + up, 0), (right + up, 0)

        self.compare(name + (f" ({raised} one step higher)" if raised else ""), count, want)

    def resampled(self, name, rate, frames):
        """QEMU resamples by linear interpolation. The left channel rises by 480
        a frame at first, which gives the resampler's phase. The tolerance is 2
        for rounding and what an error of 0.003 frames in the phase explains."""
        step = rate / RATE
        rise = int(22 / max(step, 1))
        first = self.left[self.pos:self.pos + rise]
        if len(first) < rise:
            die(f"{name}: no signal")
        phase = sum(first[i] / 480 - i * step for i in range(2, rise)) / (rise - 2)
        if not 0 <= phase < 2:
            die(f"{name}: starts at frame {phase:.3f}")

        def want(i):
            x = i * step + phase
            n = int(x)
            ref = []
            for c in range(2):
                a, b = (triangle(k, c) if k < frames else 0 for k in (n, n + 1))
                ref.append((a + (b - a) * (x - n), 2 + 0.003 * abs(b - a)))
            return ref

        self.compare(name, int((frames - phase) / step) + 1, want)


def plain(w):
    for name, seed, count, source, channels in (
            ("S16 stereo", 1, 30001, noise, 2), ("U8 stereo", 3, 15001, noise8, 2),
            ("S16 mono", 2, 15001, noise, 1), ("U8 mono", 4, 15001, noise8, 1),
            ("S16 big-endian stereo", 13, 15001, noise, 2),
            ("S16 big-endian mono", 14, 15001, noise, 1),
            ("7 periods of 999 frames", 5, 35001, noise, 2),
            ("2 periods of 512 frames", 10, 30001, noise, 2)):
        w.silence()
        w.exact(name, count, source, seed, channels=channels)
    for rate, count in ((48000, 30000), (32000, 12000), (22050, 12000), (16000, 8000),
                        (11025, 6000), (8000, 4000)):
        w.silence()
        w.resampled(f"{rate} Hz", rate, count)

    # Three periods, silence for the ones that came too late, and the rest.
    w.silence()
    w.exact("before the underrun", 3 * PERIOD, noise, 9)
    gap = w.silence()
    if gap < PERIOD or gap % PERIOD:
        die(f"underrun: {gap} silent frames, not a number of periods")
    w.exact("after the underrun", 5 * PERIOD, noise, 9, first=3 * PERIOD)
    print(f"wave: underrun: {gap} silent frames")

    for name, seed, count, source, channels in (
            ("5 periods of 777 bytes", 6, 20001, noise8, 1),
            ("without interrupts", 7, 20001, noise, 2),
            ("with interrupts again", 8, 20001, noise8, 2)):
        w.silence()
        w.exact(name, count, source, seed, channels=channels)
    # Here silent 8-bit streams follow each other, and QEMU may add two up. That
    # is allowed nowhere else, as it is what wrong padding looks like.
    w.SILENT = *Codec.SILENT, (2 * SILENT8, 2 * SILENT8)
    w.silence()
    w.SILENT = Codec.SILENT
    w.exact("after a stopped codec", 4 * PERIOD + 1, noise8, 11)
    w.silence()
    w.exact("after a bad DMA count", 4 * PERIOD + 1, noise, 12)


def moved(w):
    w.silence()
    w.exact("S16 stereo", 30001, noise, 1)
    for _ in range(3):              # twice with the driver loaded again
        w.silence()
        w.exact("U8 stereo", 15001, noise8, 3)


run(Codec, {"plain": plain, "moved": moved}, *sys.argv[1:])
