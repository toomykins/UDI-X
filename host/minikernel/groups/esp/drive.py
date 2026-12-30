# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Make disk 6 slow and fast again when the guest asks for it."""


def drive(guest):
    if guest.variant == "badimage":
        guest.wait_for(r"FAIL: esp disk 2.*", 60)
        return
    # The plain boot tests a timeout and then the unbind, the other only that.
    for _ in range(2 if guest.variant == "" else 1):
        for state, rate in (("slow", 1024), ("fast", 0)):
            guest.request(f"disk 6 {state}", 60)
            # Not QMP: its argument names have underscores, which command() replaces.
            error = guest.monitor(f"block_set_io_throttle d6 {rate} 0 0 0 0 0").strip()
            guest.require(not error, error)
            guest.answer()
