# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/common/pcm_wave.py -- check the WAV file of a sound
card test. pcm_test.c plays the same signals. The noise is never 0, so its first
and last frame are known exactly. Everything between the segments must be
silent."""
import array
import sys
import wave

RATE = 44100
PERIOD = 1024


def noise(seed, frame, channel):
    x = (seed << 20 | frame << 1 | channel) * 0x9E3779B1 & 0xFFFFFFFF
    x ^= x >> 15
    x = x * 0x85EBCA6B & 0xFFFFFFFF
    x ^= x >> 13
    return ((x & 0x3FFF) - 0x2000) | 1


def noise8(seed, frame, channel):
    """Half as loud in 8 bits, at the scale of 16."""
    return (noise(seed, frame, channel) >> 7 | 1) * 256


def triangle(frame, channel):
    length = 63 if channel else 100
    v = frame % length * 48000 // length
    return v if v < 12000 else 24000 - v if v < 36000 else v - 48000


def die(text):
    sys.exit("wave: " + text)


class Wave:
    # frames that are silent for the card under test
    SILENT = ((0, 0),)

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
        """Skip silent frames. Return how many."""
        start = self.pos
        while self.pos < len(self.left) and (self.left[self.pos],
                                             self.right[self.pos]) in self.SILENT:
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


def run(cls, boots, path, boot, fault=None):
    """boots[boot](wave) checks the whole file. With a fault the file's contents
    are falsified first: one sample changed by 1 (left alone if fault is None),
    or one frame dropped."""
    w = cls(path)
    w.silence()
    if fault == "sample":
        w.right[w.pos + 12345] += 1
    elif fault == "frame":
        del w.left[w.pos + 9999], w.right[w.pos + 9999]
    boots[boot](w)
    w.silence()
    if w.pos != len(w.left):
        die(f"unexpected signal at frame {w.pos}")
