# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Look for mono mk_pattern() samples in the stereo sound that QEMU recorded.

    wave.py FILE SEED BYTES
"""

import importlib.util
from pathlib import Path
import sys

sys.dont_write_bytecode = True
spec = importlib.util.spec_from_file_location(
    "drive_group", Path(__file__).resolve().parents[2] / "drive_group.py")
drive_group = importlib.util.module_from_spec(spec)
spec.loader.exec_module(drive_group)

data = Path(sys.argv[1]).read_bytes()
mono = drive_group.pattern(int(sys.argv[2]), 0, int(sys.argv[3]))
want = b"".join(mono[i:i + 2] * 2 for i in range(0, len(mono), 2))
at = data.find(want)
if at < 0 or data.find(want, at + 1) >= 0:
    sys.exit(f"{len(mono)} bytes of sound: not found once in {len(data)}")
print(f"PASS: host: {len(mono)} bytes of sound recorded unchanged")
