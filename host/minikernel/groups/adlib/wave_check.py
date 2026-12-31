#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/adlib/wave_check.py -- check QEMU's WAV file.

    wave_check.py FILE RATE [pitch|voice|end]

Finds the notes of test.c between the silences and compares pitch, level, shape
and length with what the YM3812's formulas give. With a third argument the
file or the expectation is falsified first: the first note 0.5 % higher, no
voice at 700 Hz in the chord, or a click at the end of the file.
"""
import array
import math
import sys
import wave

FULL = 16383                        # one voice at level 0 in QEMU's model
SAMPLE = 3579545 / 72
PITCHES = [440, 10, 27.5, 55, 110, 261.626, 1000, 3000, 6208]
CHORD = [200 + 100 * k for k in range(9)]


def die(text):
    sys.exit("wave: " + text)


def decibel(x):
    return FULL * 10 ** (-x / 20)


def chip(hertz):
    """The nearest frequency that the chip has."""
    return min((round(hertz * 2 ** (20 - block) / SAMPLE) * SAMPLE / 2 ** (20 - block)
                for block in range(8)
                if round(hertz * 2 ** (20 - block) / SAMPLE) < 1024),
               key=lambda f: abs(f - hertz))


class Segment:
    def __init__(self, name, pcm, start, rate):
        self.name, self.pcm, self.start, self.rate = name, pcm, start, rate
        self.ms = len(pcm) / rate * 1000

    def cut(self, start, end):
        a, b = (int(ms * self.rate / 1000) for ms in (start, end))
        return Segment(self.name, self.pcm[a:b], a, self.rate)

    def require(self, what, got, want, tolerance):
        if abs(got - want) > tolerance:
            die(f"{self.name}: {what} {got:.4g}, expected {want:.4g}")

    def lasts(self, ms):
        # QEMU's audio timer runs every millisecond here.
        self.require("length in ms", self.ms, ms, 6)
        return self

    def pitch(self, hertz, tolerance):
        """From the first to the last time that the signal rises through 0."""
        rises = [i + self.pcm[i] / (self.pcm[i] - self.pcm[i + 1])
                 for i in range(len(self.pcm) - 1) if self.pcm[i] < 0 <= self.pcm[i + 1]]
        if len(rises) < 2:
            die(f"{self.name}: no {hertz} Hz")
        got = (len(rises) - 1) * self.rate / (rises[-1] - rises[0])
        self.require("frequency", got, chip(hertz), tolerance * hertz)
        return got

    def level(self, hertz):
        """The amplitude of one frequency, seen through a Hann window."""
        n = len(self.pcm)
        re = im = 0.0
        for i, x in enumerate(self.pcm):
            w = x * (1 - math.cos(2 * math.pi * i / n))
            re += w * math.cos(2 * math.pi * hertz * i / self.rate)
            im += w * math.sin(2 * math.pi * hertz * i / self.rate)
        return 2 * math.hypot(re, im) / n


def split(pcm, rate):
    """The parts with 40 ms of silence around them."""
    found, first, last = [], None, 0
    for i, x in enumerate(pcm):
        if x == 0:
            continue
        if first is not None and i - last > rate * 0.04:
            found.append((first, last + 1))
            first = None
        if first is None:
            first = i
        last = i
    if first is not None:
        found.append((first, last + 1))
    return found


def main(path, rate, fault=None):
    rate = int(rate)
    with wave.open(path, "rb") as w:
        got = w.getnchannels(), w.getsampwidth(), w.getframerate()
        if got != (1, 2, rate):
            die(f"channels, sample bytes, rate {got}")
        pcm = array.array("h", w.readframes(w.getnframes()))
    if sys.byteorder == "big":
        pcm.byteswap()
    if fault == "end":
        pcm[-1] = 100
    names = [f"note {k + 1}" for k in range(9)] + [
        "soft", "half sine", "FM", "release", "chord", "quiet",
        "registers", "unbind"]
    parts = split(pcm, rate)
    for a, b in parts:
        print(f"wave: sound from {a / rate * 1000:.0f} to {b / rate * 1000:.0f} ms")
    if len(parts) != len(names):
        die(f"{len(parts)} sounds, not {len(names)}")
    s = {name: Segment(name, pcm[a:b], a, rate) for name, (a, b) in zip(names, parts)}

    for k, hertz in enumerate(PITCHES):
        note = s[names[k]].lasts(300)
        got = note.pitch(hertz * (1.005 if fault == "pitch" and k == 0 else 1), 0.001)
        if hertz >= 100:            # a sine and nothing else
            part = note.cut(20, 270)
            part.require("level", part.level(got), FULL, FULL * 0.01)
            for harmonic in 2, 3:
                if hertz * harmonic < rate / 2:
                    part.require("harmonic", part.level(got * harmonic), 0, FULL * 0.005)
        print(f"wave: {note.name}: {got:.3f} Hz, asked for {hertz}")

    f = chip(440)
    soft = s["soft"].lasts(200).cut(20, 170)
    soft.pitch(440, 0.001)
    soft.require("level", soft.level(f), decibel(12), FULL * 0.005)

    half = s["half sine"].lasts(200).cut(20, 170)
    half.require("lowest sample", min(half.pcm), 0, 0)
    for harmonic, want in (1, 1 / 2), (2, 2 / 3 / math.pi), (3, 0):
        half.require(f"harmonic {harmonic}", half.level(f * harmonic), FULL * want, FULL * 0.01)

    # QEMU lets a modulator at full level move the phase by four periods.
    fm = s["FM"].lasts(200).cut(20, 170)
    depth = 2 * math.pi * 4 * 10 ** (-18 / 20)
    model = Segment("model", [FULL * math.sin(p + depth * math.sin(2 * p)) for p in (
        2 * math.pi * f * i / rate for i in range(len(fm.pcm)))], 0, rate)
    for harmonic in 1, 2, 3, 5, 7:
        want = model.level(f * harmonic)
        fm.require(f"harmonic {harmonic}", fm.level(f * harmonic), want, FULL * 0.02)
        print(f"wave: FM: harmonic {harmonic} at {want / FULL * 100:.1f} %")

    # The level falls by the same number of decibels in equal times.
    for name in "release", "registers":
        note = s[name]
        note.cut(20, 170).pitch(440, 0.001)
        levels = [note.cut(t, t + 50).level(f) for t in (100, 230, 280, 330)]
        note.require("level", levels[0], FULL, FULL * 0.02)
        steps = [20 * math.log10(a / b) for a, b in zip(levels[1:], levels[2:])]
        if steps[0] < 1:
            die(f"{name}: no release")
        note.require("second step in dB", steps[1], steps[0], steps[0] * 0.05)
        note.cut(230, 380).pitch(440, 0.001)
        print(f"wave: {name}: falls by {steps[0]:.1f} dB in 50 ms")

    chord = s["chord"].lasts(300).cut(20, 270)
    for hertz in CHORD:
        want = 0 if fault == "voice" and hertz == 700 else decibel(18)
        chord.require(f"level at {hertz} Hz", chord.level(chip(hertz)), want, FULL * 0.005)
    chord.require("level at 450 Hz", chord.level(450), 0, FULL * 0.002)
    print("wave: chord: nine voices at one level")

    # Level 63, which only a reset has set. The patch of the chord had 24.
    quiet = s["quiet"].lasts(200).cut(20, 170)
    quiet.pitch(440, 0.001)
    quiet.require("level", quiet.level(f), decibel(63 * 0.75), 4)

    s["unbind"].lasts(200).cut(20, 170).pitch(660, 0.001)
    if parts[-1][1] > len(pcm) - rate * 0.2:
        die("no silence after the unbind")


main(*sys.argv[1:])
