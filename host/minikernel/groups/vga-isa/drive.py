# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Compare the display's screendumps with an independent copy of the picture."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "bochs-vga"))
from scene import drive  # noqa: E402, F401
