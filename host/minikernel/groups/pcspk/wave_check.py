#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/pcspk/wave_check.py -- check QEMU's WAV file.

    wave_check.py FILE [pitch|time]

SCORE is what test.c plays, and the timer's count for each tone is computed
here again. The file is in the speaker's own format, so a tone is runs of equal
samples, half a period each. QEMU writes nothing while the speaker is off: the
tones follow each other directly, with one run cut short where they meet. With
a second argument the first tone's expectation is falsified, by 0.5 % or 60 ms.
"""
import sys
import wave

RATE = 32000
CLOCK = 14318180 / 12
SCORE = [                           # Hz, ms
    (440, 300), (100, 400), (1000, 200), (18.207, 500), (4000, 150), (15000, 100),
    (500, 220),                     # until told otherwise
    (700, 100), (1400, 100), (700, 80), (880, 250),
    (300, 150),                     # ended by the unbind
]
# QEMU starts and stops the sound when its audio timer runs, every millisecond
# here. A half period cut short is not counted. QEMU fills its buffer at the
# first start. At each stop some of it stays behind and comes out at the next
# start, or never after the last one.
EARLY, LATE = 5, 5                  # ms, and half a period more to be early
FIRST_LATE, LAST_EARLY = 40, 45
# QEMU loops a buffer of up to 1792 samples that holds whole periods.
PITCH_TOLERANCE = 0.0006


def die(text):
    sys.exit("wave: " + text)


def read(path):
    """The lengths of the runs of equal samples."""
    with wave.open(path, "rb") as w:
        got = w.getnchannels(), w.getsampwidth(), w.getframerate()
        if got != (1, 1, RATE):
            die(f"channels, sample bytes, rate {got}")
        pcm = w.readframes(w.getnframes())
    runs = []
    last = None
    for sample in pcm:
        if sample == last:
            runs[-1] += 1
        else:
            runs.append(1)
        last = sample
    if runs and len(set(pcm)) != 2:
        die(f"{len(set(pcm))} different samples in a square wave")
    return runs


def main(path, fault=None):
    runs = read(path)
    at = 0
    for n, (hertz, ms) in enumerate(SCORE, 1):
        half = round(CLOCK / hertz) / CLOCK * RATE / 2
        early = LAST_EARLY if n == len(SCORE) else EARLY
        late = FIRST_LATE if n == 1 else LATE
        if n == 1 and fault == "pitch":
            half *= 1.005
        if n == 1 and fault == "time":
            ms += 60

        def fits(k):
            return k < len(runs) and abs(runs[k] - half) < 1.01

        if not fits(at) or not fits(at + 1):
            at += 1                 # the cut run
        first = at
        while fits(at):
            at += 1
        count = at - first
        if count < 10:
            die(f"{n - 1} tones, but no {hertz} Hz after them")
        length = sum(runs[first:at])
        error = length / count / half - 1
        if abs(error) > PITCH_TOLERANCE:
            die(f"tone {n}: {hertz} Hz is off by {error * 100:.2f} %")
        took = length / RATE * 1000
        if not ms - early - half / RATE * 1000 <= took <= ms + late:
            die(f"tone {n}: {hertz} Hz for {took:.0f} ms, not {ms}")
        print(f"wave: tone {n}: {RATE / 2 * count / length:.2f} Hz for {took:.0f} ms")
    if at < len(runs) - 1:
        die(f"sound after the last tone, {len(runs) - at} half periods")


main(*sys.argv[1:])
