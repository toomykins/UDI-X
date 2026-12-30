#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/virtio-sound/wave_check.py -- check QEMU's WAV file.

    wave_check.py FILE [sample|frame]

The signals of test.c are computed here again. The noise is never 0, so its
first and last frame are known exactly. Everything between the signals must be
silent. With a second argument the file's contents are falsified first: one
sample changed by 1, or one frame dropped.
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

    def frame(self, i):
        return self.left[i], self.right[i]

    def silence(self):
        """Skip silent frames and return their number."""
        start = self.pos
        while self.pos < len(self.left) and self.frame(self.pos) == (0, 0):
            self.pos += 1
        return self.pos - start

    def compare(self, name, count, want):
        """The next count frames against want(i): (sample, tolerance) per channel."""
        if self.pos + count > len(self.left):
            die(f"{name}: the file ends {self.pos + count - len(self.left)} frames early")
        for i in range(count):
            got, ref = self.frame(self.pos + i), want(i)
            if any(abs(g - r) > t for g, (r, t) in zip(got, ref)):
                die(f"{name}: frame {i} is {got}, expected {tuple(round(r) for r, _ in ref)}")
        self.pos += count
        print(f"wave: {name}: {count} frames")

    def noise(self, name, seed, count, first=0):
        self.compare(name, count, lambda i: tuple((noise(seed, first + i, c), 0) for c in (0, 1)))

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

    w.noise("S16", 1, 30001)
    w.silence()
    w.noise("7 periods of 999 frames", 2, 35001)
    w.silence()
    w.noise("S32", 3, 20001)
    w.silence()
    w.compare("F32 mono", 20001, lambda i: ((noise(4, i, 0), 1),) * 2)
    w.silence()
    # QEMU takes 127 for the middle of the unsigned range, so that the driver's
    # silence after the last frame is not silent for it.
    w.compare("U8", 20001, lambda i: tuple(((noise(5, i, c) >> 8) + 1 << 8, 0) for c in (0, 1)))
    w.compare("U8 silence", -20001 % 2048, lambda i: ((256, 0), (256, 0)))
    for rate, frames in (44100, 30000), (22050, 12000), (8000, 5000):
        w.silence()
        w.resampled(rate, frames)

    # The second stream starts somewhere in the first one. Its 4096 frames are
    # what is left when the first one is subtracted.
    w.silence()
    count = 24 * 1024
    rest = [tuple(g - noise(11, i, c) for c, g in enumerate(w.frame(w.pos + i))) for i in range(count)]
    start = next((i for i in range(count) if rest[i] != (0, 0)), count)
    if not 1024 < start < count - 4096:
        die(f"mixing: the second stream starts at frame {start}")
    for i in range(start, count):
        k = i - start
        want = (noise(12, k, 0), noise(12, k, 1)) if k < 4096 else (0, 0)
        if rest[i] != want:
            die(f"mixing: frame {k} of the second stream is {rest[i]}, expected {want}")
    w.pos += count
    print(f"wave: mixing: {count} frames, 4096 more from {start} on")

    # Three periods, silence for the ones that came too late, and the rest.
    w.silence()
    w.noise("before the underrun", 7, 3 * 1024)
    gap = w.silence()
    if gap < 1024:
        die(f"underrun: only {gap} silent frames")
    w.noise("after the underrun", 7, 5 * 1024, first=3 * 1024)
    print(f"wave: underrun: {gap} silent frames")

    # The WAV file has its own clock, which stops while no stream runs. The
    # guest checks that STOP takes effect.
    w.silence()
    w.noise("across STOP and START", 13, 12 * 1024)

    w.silence()
    w.noise("after FLUSH", 14, 9000)
    w.silence()
    w.noise("without interrupts", 9, 20001)
    w.silence()
    w.noise("second stream", 10, 20001)

    w.silence()
    if w.pos != len(w.left):
        die(f"unexpected signal at frame {w.pos}")


main(*sys.argv[1:])
