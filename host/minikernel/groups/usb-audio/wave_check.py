#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/usb-audio/wave_check.py -- check QEMU's WAV file.

    wave_check.py FILE [sample|frame]

The noise of test.c is computed here again. It is never 0, so its first and
last frame are known exactly. Everything between the segments must be silent.
With a second argument the file's contents are falsified first: one sample
changed by 1, or one frame dropped.
"""
import array
import sys
import wave

PERIOD = 1024


def noise(seed, frame, channel):
    x = (seed << 24 | frame << 3 | channel) * 0x9E3779B1 & 0xFFFFFFFF
    x ^= x >> 15
    x = x * 0x85EBCA6B & 0xFFFFFFFF
    x ^= x >> 13
    return ((x & 0x3FFF) - 0x2000) | 1


def die(text):
    sys.exit("wave: " + text)


class Wave:
    def __init__(self, path):
        with wave.open(path, "rb") as w:
            got = w.getnchannels(), w.getsampwidth(), w.getframerate()
            if got != (2, 2, 48000):
                die(f"channels, sample bytes, rate {got}")
            pcm = array.array("h", w.readframes(w.getnframes()))
        if sys.byteorder == "big":
            pcm.byteswap()
        self.frames = list(zip(pcm[0::2], pcm[1::2]))
        self.pos = 0

    def silence(self):
        """Skip silent frames and return their number."""
        start = self.pos
        while self.pos < len(self.frames) and not any(self.frames[self.pos]):
            self.pos += 1
        return self.pos - start

    def noise(self, name, seed, count, first=0, scale=(255, 255)):
        """The next count frames. scale: of 255, for each channel. QEMU drops or
        rounds the fraction, hence a tolerance of 1."""
        if self.pos + count > len(self.frames):
            die(f"{name}: the file ends {self.pos + count - len(self.frames)} frames early")
        for i in range(count):
            got = self.frames[self.pos + i]
            want = [noise(seed, first + i, c) * s / 255 for c, s in enumerate(scale)]
            if any(abs(g - w) > (s != 255) for g, w, s in zip(got, want, scale)):
                die(f"{name}: frame {i} is {got}, expected {tuple(map(round, want))}")
        self.pos += count
        print(f"wave: {name}: {count} frames")

    def matching(self, seed):
        """How many frames of this noise come next?"""
        n = 0
        while self.pos + n < len(self.frames) and self.frames[self.pos + n] == tuple(
                noise(seed, n, c) for c in (0, 1)):
            n += 1
        return n


def main(path, fault=None):
    w = Wave(path)
    w.silence()
    if fault == "sample":
        left, right = w.frames[w.pos + 12345]
        w.frames[w.pos + 12345] = left, right + 1
    elif fault == "frame":
        del w.frames[w.pos + 9999]
    w.noise("full volume", 1, 30001)

    # The muted segment, noise and all, is 24 periods of silence here.
    gap = w.silence()
    if gap < 24 * PERIOD:
        die(f"muted: only {gap} silent frames")
    print(f"wave: muted: {gap} silent frames")
    w.noise("attenuated", 3, 20001, scale=(200, 88))
    w.silence()
    w.noise("7 periods of 999 frames", 4, 20001)
    w.silence()
    w.noise("2 periods of 100 frames", 5, 5001)

    # Three periods, silence for the ones that came too late, and the rest.
    w.silence()
    w.noise("before the underrun", 7, 3 * PERIOD)
    gap = w.silence()
    if not 9000 < gap < 10500:
        die(f"underrun: {gap} silent frames")
    w.noise("after the underrun", 7, 5 * PERIOD, first=3 * PERIOD)
    print(f"wave: underrun: {gap} silent frames")

    # Stopped somewhere, and once more from the start of the unfinished buffer.
    w.silence()
    n = w.matching(8)
    if not 3 * PERIOD < n < 4 * PERIOD or n % 48:
        die(f"stopped after {n} frames")
    w.noise("before the stop", 8, n)
    w.silence()
    w.noise("after the start", 8, 4 * PERIOD, first=3 * PERIOD)

    w.silence()
    if w.pos != len(w.frames):
        die(f"unexpected signal at frame {w.pos}")


if __name__ == "__main__":
    main(*sys.argv[1:])
