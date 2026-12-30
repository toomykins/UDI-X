#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/es1370/wave_check.py -- check QEMU's WAV file.

    wave_check.py FILE [sample|frame]

The signals of test.c are computed here again. The noise is never 0, so its
first and last frame are known exactly. Everything between the segments must
be silent. With a second argument the file's contents are falsified first: one
sample changed by 1, or one frame dropped.
"""
import array
import sys
import wave

RATE = 44100
PERIOD = 1024
SILENT8 = 256                       # 8-bit silence, see noise8()


def noise(seed, frame, channel):
    x = (seed << 20 | frame << 1 | channel) * 0x9E3779B1 & 0xFFFFFFFF
    x ^= x >> 15
    x = x * 0x85EBCA6B & 0xFFFFFFFF
    x ^= x >> 13
    return ((x & 0x3FFF) - 0x2000) | 1


def noise8(seed, frame, channel):
    """Half as loud in 8 bits, at the scale of 16. QEMU takes 0x7F, not 0x80, for the
    middle, so everything is one step higher."""
    return (noise(seed, frame, channel) >> 7 | 1) * 256 + SILENT8


def triangle(frame, length):
    v = frame % length * 48000 // length
    return v if v < 12000 else 24000 - v if v < 36000 else v - 48000


def die(text):
    sys.exit("wave: " + text)


class Wave:
    def __init__(self, path):
        with wave.open(path, "rb") as w:
            got = w.getnchannels(), w.getsampwidth(), w.getframerate()
            if got != (2, 2, RATE):
                die(f"channels, sample bytes, rate {got}, expected (2, 2, {RATE})")
            pcm = array.array("h", w.readframes(w.getnframes()))
        if sys.byteorder == "big":
            pcm.byteswap()
        self.left, self.right = pcm[0::2], pcm[1::2]
        self.pos = 0
        self.after8 = False

    def frame(self):
        if self.pos < len(self.left):
            return self.left[self.pos], self.right[self.pos]
        return None

    def silence(self):
        """Skip silent frames and return their number."""
        start = self.pos
        # an 8-bit stream is silent at another level until it stops
        while self.after8 and self.frame() == (SILENT8, SILENT8):
            self.pos += 1
        self.after8 = False
        while self.frame() == (0, 0):
            self.pos += 1
        return self.pos - start

    def compare(self, name, count, want):
        """The next count frames against want(i): (sample, tolerance) per channel."""
        if self.pos + count > len(self.left):
            die(f"{name}: the file ends {self.pos + count - len(self.left)} frames early")
        for i in range(count):
            got = self.left[self.pos + i], self.right[self.pos + i]
            ref = want(i)
            if any(abs(g - r) > t for g, (r, t) in zip(got, ref)):
                die(f"{name}: frame {i} is {got}, expected {tuple(round(r) for r, _ in ref)}")
        self.pos += count
        print(f"wave: {name}: {count} frames")

    def exact(self, name, count, sample):
        """sample(frame, channel), without any tolerance."""
        self.compare(name, count, lambda i: ((sample(i, 0), 0), (sample(i, 1), 0)))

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
            for length in (100, 63):
                a, b = (triangle(k, length) if k < frames else 0 for k in (n, n + 1))
                ref.append((a + (b - a) * (x - n), 2 + 0.003 * abs(b - a)))
            return ref

        self.compare(name, int((frames - phase) / step) + 1, want)


def main(path, fault=None):
    w = Wave(path)
    w.silence()
    if fault == "sample":
        w.right[w.pos + 12345] += 1
    elif fault == "frame":
        del w.left[w.pos + 9999], w.right[w.pos + 9999]

    # the segments in plain[]: a mono signal goes to both sides
    for name, seed, count, source, channels in (
            ("DAC1 S16 stereo", 1, 30001, noise, 2), ("DAC2 S16 stereo", 2, 30001, noise, 2),
            ("DAC1 S16 mono", 3, 15001, noise, 1), ("DAC2 S16 mono", 4, 15001, noise, 1),
            ("DAC1 U8 stereo", 5, 15001, noise8, 2), ("DAC2 U8 stereo", 6, 15001, noise8, 2),
            ("DAC1 U8 mono", 7, 15001, noise8, 1), ("DAC2 U8 mono", 8, 15001, noise8, 1)):
        w.silence()
        w.exact(name, count, lambda i, c: source(seed, i, c if channels == 2 else 0))
        w.after8 = source is noise8
    # The rates that the clock dividers give, 1411200 Hz / 29 and / 176, are
    # what QEMU uses, in whole numbers.
    for name, rate, count in (("DAC1 22050 Hz", 22050, 12000), ("DAC1 11025 Hz", 11025, 6000),
                              ("DAC2 48662 Hz", 48662, 30000), ("DAC2 8018 Hz", 8018, 5000)):
        w.silence()
        w.resampled(name, rate, count)

    w.silence()
    w.exact("DAC1 + DAC2, linked", 20001, lambda i, c: noise8(12, i, c) + noise(13, i, c))
    w.after8 = True

    # Three periods, silence for the ones that came too late, and the rest.
    w.silence()
    w.exact("before the underrun", 3 * PERIOD, lambda i, c: noise(14, i, c))
    gap = w.silence()
    if gap < PERIOD or gap % PERIOD:
        die(f"underrun: {gap} silent frames, not a number of periods")
    w.exact("after the underrun", 5 * PERIOD, lambda i, c: noise(14, i + 3 * PERIOD, c))
    print(f"wave: underrun: {gap} silent frames")

    for name, seed, count in (("7 periods of 999 frames", 9, 35001),
                              ("without interrupts", 10, 20001),
                              ("with interrupts again", 11, 20001)):
        w.silence()
        w.exact(name, count, lambda i, c: noise(seed, i, c))

    w.silence()
    if w.pos != len(w.left):
        die(f"unexpected signal at frame {w.pos}")


main(*sys.argv[1:])
