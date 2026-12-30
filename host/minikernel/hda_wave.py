#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/hda_wave.py -- check what kernel/hda.c played (QEMU's WAV file).

    hda_wave.py FILE

The signals are computed here again, see segments[], noise() and triangle() in
kernel/hda.c. The noise is never 0, so the first and the last frame of a
segment are known exactly. Everything between the segments must be silent.
"""
import array
import os
import sys
import wave

RATE = 48000
HEADER = 44


def noise(seed, frame, channel):
    x = (seed << 20 | frame << 1 | channel) * 0x9E3779B1 & 0xFFFFFFFF
    x ^= x >> 15
    x = x * 0x85EBCA6B & 0xFFFFFFFF
    x ^= x >> 13
    return ((x & 0x3FFF) - 0x2000) | 1


def triangle(frame, length):
    v = frame % length * 48000 // length
    return v if v < 12000 else 24000 - v if v < 36000 else v - 48000


def load(path):
    with wave.open(path, "rb") as w:
        got = w.getnchannels(), w.getsampwidth(), w.getframerate()
        if got != (2, 2, RATE):
            sys.exit(f"{path}: channels, sample bytes, rate {got}, expected (2, 2, {RATE})")
        count = w.getnframes()
        data = w.readframes(count)
    if len(data) != 4 * count or os.path.getsize(path) != HEADER + len(data):
        sys.exit(f"{path}: the header does not match the file size")
    pcm = array.array("h", data)
    if sys.byteorder == "big":
        pcm.byteswap()
    return pcm[0::2], pcm[1::2]


class Signal:
    def __init__(self, path):
        self.left, self.right = load(path)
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
            sys.exit(f"{name}: the file ends {self.pos + count - len(self.left)} frames early")
        for i in range(count):
            got = self.left[self.pos + i], self.right[self.pos + i]
            ref = want(i)
            if any(abs(g - r) > t for g, (r, t) in zip(got, ref)):
                sys.exit(f"{name}: frame {i} is {got}, expected {tuple(round(r) for r, _ in ref)}")
        self.pos += count
        print(f"hda.wav: {name}: OK: {count} frames")


def main(path):
    s = Signal(path)

    s.silence()
    s.compare("48000 Hz", 30001, lambda i: ((noise(1, i, 0), 0), (noise(1, i, 1), 0)))

    # The muted segment has 20001 frames of signal, all of them silent here.
    gap = s.silence()
    if gap < 20001:
        sys.exit(f"muted: only {gap} silent frames")
    print(f"hda.wav: muted: OK: {gap} silent frames")

    # QEMU scales gain step 37 of 74 to 127/255.
    s.compare("left -37 dB", 20001,
              lambda i: ((noise(3, i, 0) * 127 / 255, 1), (noise(3, i, 1), 0)))

    # QEMU resamples 44100 Hz by linear interpolation. The left channel rises by
    # 480 a frame at first, which gives the phase of the resampler. The tolerance
    # is 2 for rounding and what an error of 0.003 frames in the phase explains.
    s.silence()
    step = 44100 / RATE
    first = s.left[s.pos:s.pos + 22]
    if len(first) < 22:
        sys.exit("44100 Hz: no signal")
    phase = sum(first[i] / 480 - i * step for i in range(2, 22)) / 20
    if not 0 <= phase < 2:
        sys.exit(f"44100 Hz: starts at frame {phase:.3f}")

    def resampled(i):
        x = i * step + phase
        n = int(x)
        ref = []
        for length in (100, 63):
            a, b = (triangle(k, length) if k < 30000 else 0 for k in (n, n + 1))
            ref.append((a + (b - a) * (x - n), 2 + 0.003 * abs(b - a)))
        return ref

    s.compare("44100 Hz", int((30000 - phase) / step) + 1, resampled)

    s.silence()
    if s.pos != len(s.left):
        sys.exit(f"unexpected signal at frame {s.pos}")


main(sys.argv[1])
