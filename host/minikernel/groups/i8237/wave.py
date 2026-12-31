# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Look for two blocks of mk_pattern() samples in the sound that QEMU recorded.

    wave.py FILE SEED8 SEED16 BYTES

BYTES of unsigned 8-bit mono samples, and later BYTES of signed 16-bit ones.
The recording has 16 bits and two equal channels. QEMU takes 127 as the middle of
8-bit samples, so that 255 overflows.
"""

import importlib.util
from pathlib import Path
import sys

sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location(
    "drive_group", Path(__file__).resolve().parents[2] / "drive_group.py")
drive_group = importlib.util.module_from_spec(spec)
spec.loader.exec_module(drive_group)



def frame(sample):
    return ((sample - 127) * 256 & 0xFFFF).to_bytes(2, "little") * 2


data = Path(sys.argv[1]).read_bytes()
seed8, seed16, size = map(int, sys.argv[2:])
narrow = drive_group.pattern(seed8, 0, size)
wide = drive_group.pattern(seed16, 0, size)
first = data.find(b"".join(map(frame, narrow)))
second = data.find(b"".join(wide[i:i + 2] * 2 for i in range(0, size, 2)))
if not 0 <= first < second:
    sys.exit(f"sound at {first} and {second} of {len(data)} bytes")
print(f"PASS: host: {size} bytes of 8-bit and of 16-bit sound recorded unchanged")
