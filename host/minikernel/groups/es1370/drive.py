# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""See what the driver writes to the codec. QEMU's ES1370 ignores it, but QEMU
can log every register access."""

import re

WRITE = re.compile(r"memory_region_ops_write .* addr 0x([0-9a-f]+) value 0x([0-9a-f]+) "
                   r"size \d+ name 'es1370'")

# AK4531 registers in ascending order: 5 bits of attenuation by 2 dB, 0x80 to
# mute. The master starts at 0 dB, the others at +12 dB. All is muted at 0 dB.
VOLUMES = [(0, 0x80), (1, 0x80)] + [(r, 0x86) for r in range(2, 6)]
START = ([(0x16, 0x03)] +                                       # power on
         VOLUMES + [(r, 0x9F) for r in range(6, 14)] +          # inputs off,
         [(0x0E, 0x86), (0x0F, 0x87)] +                         # but the microphone
         [(0x10, 0x60), (0x11, 0x0C)] +                         # both DACs are heard
         [(0x12, 1), (0x13, 1), (0x14, 0), (0x15, 0)] +         # record it, left and right
         [(0x17, 0), (0x18, 0), (0x19, 0)])
# What codec() in test.c sets, one line for each request.
CHANGES = [
    (0x00, 0x81), (0x01, 0x9F),                                 # master -2, -62 dB
    (0x00, 0x01), (0x01, 0x1F),                                 # not muted
    (0x04, 0x80), (0x05, 0x9F),                                 # DAC1 +12, -50 dB
    (0x03, 0x80),                                               # DAC2 0, +12 dB
    (0x02, 0x06), (0x03, 0x00),                                 # not muted
    (0x0E, 0x85),                                               # microphone +2 dB
    (0x0E, 0x05),                                               # not muted
    (0x08, 5), (0x09, 4), (0x0E, 0x9F), (0x12, 0x10), (0x13, 0x08),     # line +2, +4 dB
    (0x06, 5), (0x07, 4), (0x08, 0x9F), (0x09, 0x9F), (0x12, 4), (0x13, 2),     # CD
    (0x06, 0x9F), (0x07, 0x9F), (0x0A, 5), (0x0B, 4),           # aux
    (0x12, 0), (0x13, 0), (0x14, 0x10), (0x15, 0x08),
    (0x0A, 0x9F), (0x0B, 0x9F), (0x0E, 5),                      # microphone
    (0x12, 1), (0x13, 1), (0x14, 0), (0x15, 0),
    (0x05, 0x80),                                               # DAC1 right +12 dB
    (0x04, 0x86), (0x05, 0x9F),                                 # DAC1 0, -50 dB
]


def codec_writes(guest):
    out = []
    for line in (guest.run / "trace.log").read_text(errors="replace").splitlines():
        match = WRITE.search(line)
        if match and int(match[1], 16) & 0xFF == 0x10:
            value = int(match[2], 16)
            guest.require(value < 0x10000, f"codec access {line!r}")
            out.append((value >> 8, value & 0xFF))
    return out


def drive(guest):
    guest.request("codec initialized")
    got = codec_writes(guest)
    guest.require(got == START, f"codec set up with {got}")
    guest.passed(f"{len(got)} codec registers set up, all muted")
    guest.answer()
    guest.request("codec done")
    guest.monitor("trace-event memory_region_ops_write off")
    got = codec_writes(guest)[len(START):]
    guest.require(got == CHANGES, f"controls wrote {got}")
    guest.passed(f"the controls made the expected {len(got)} codec writes")
    guest.answer()
    guest.wait_for("MK GROUP RESULT.*", 110)
