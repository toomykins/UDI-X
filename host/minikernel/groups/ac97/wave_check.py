#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/ac97/wave_check.py -- check QEMU's WAV file.

    wave_check.py FILE [sample|frame]

The signals of test.c's segments[] are computed here again. The noise is never
0, so its first and last frame are known exactly. Everything between the
segments must be silent. With a second argument the file's contents are
falsified first: one sample changed by 1, or one frame dropped.
"""
import array
import sys
import wave

RATE = 48000


def noise(seed, frame, channel):
    x = (seed << 20 | frame << 1 | channel) * 0x9E3779B1 & 0xFFFFFFFF
    x ^= x >> 15
    x = x * 0x85EBCA6B & 0xFFFFFFFF
    x ^= x >> 13
    return ((x & 0x3FFF) - 0x2000) | 1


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

    def silence(self):
        """Skip silent frames and return their number."""
        start = self.pos
        while self.pos < len(self.left) and not (self.left[self.pos] or self.right[self.pos]):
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

    def noise(self, name, seed, count, first=0, scale=(255, 255)):
        self.compare(name, count, lambda i: tuple(
            (noise(seed, first + i, c) * scale[c] / 255, scale[c] != 255) for c in (0, 1)))

    def resampled(self, rate, frames):
        """QEMU resamples by linear interpolation. The left channel rises by 480
        a frame at first, which gives the resampler's phase. The tolerance is 2
        for rounding and what an error of 0.003 frames in the phase explains."""
        step = rate / RATE
        first = self.left[self.pos:self.pos + 22]
        if len(first) < 22:
            die(f"{rate} Hz: no signal")
        phase = sum(first[i] / 480 - i * step for i in range(2, 22)) / 20
        if not 0 <= phase < 2:
            die(f"{rate} Hz: starts at frame {phase:.3f}")

        def want(i):
            x = i * step + phase
            n = int(x)
            ref = []
            for length in (100, 63):
                a, b = (triangle(k, length) if k < frames else 0 for k in (n, n + 1))
                ref.append((a + (b - a) * (x - n), 2 + 0.003 * abs(b - a)))
            return ref

        self.compare(f"{rate} Hz", int((frames - phase) / step) + 1, want)


def main(path, fault=None):
    w = Wave(path)
    w.silence()
    if fault == "sample":
        w.right[w.pos + 12345] += 1
    elif fault == "frame":
        del w.left[w.pos + 9999], w.right[w.pos + 9999]

    w.noise("48000 Hz", 1, 30001)

    # The muted segment has 20001 frames of signal, all of them silent here.
    gap = w.silence()
    if gap < 20001:
        die(f"muted: only {gap} silent frames")
    print(f"wave: muted: {gap} silent frames")

    # Step 25 of 63 leaves 255 - 255 * 25 // 63 = 154 of 255 in QEMU, and step 9
    # of 31 leaves 181. It multiplies the two and drops the fraction.
    w.noise("master -37.5 dB left, PCM -1.5 dB right", 3, 20001,
            scale=(154, 255 - 255 * 9 // 31))

    for rate, frames in (44100, 30000), (22050, 12000), (8000, 5000):
        w.silence()
        w.resampled(rate, frames)

    # Three periods, silence for the ones that came too late, and the rest.
    w.silence()
    w.noise("before the underrun", 7, 3 * 1024)
    gap = w.silence()
    if gap < 1024 or gap % 1024:
        die(f"underrun: {gap} silent frames, not a number of periods")
    w.noise("after the underrun", 7, 5 * 1024, first=3 * 1024)
    print(f"wave: underrun: {gap} silent frames")

    w.silence()
    w.noise("7 periods of 999 frames", 8, 35001)
    w.silence()
    w.noise("without interrupts", 9, 20001)
    w.silence()
    w.noise("with interrupts again", 10, 20001)

    w.silence()
    if w.pos != len(w.left):
        die(f"unexpected signal at frame {w.pos}")


main(*sys.argv[1:])
