# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Change the disk in the second drive when the guest asks for it."""


def drive(guest):
    if guest.variant == "badimage":
        guest.wait_for(r"FAIL: fdc drive 0.*")
        return
    if guest.variant == "noirq":
        return
    requests = ["insert 180k", "insert 320k"] if guest.variant == "5inch" else \
        ["eject", "insert 720k"] * 2
    for request in requests:
        guest.request(request)
        if request == "eject":
            guest.command("eject", device="floppy1", force=True)
        else:
            guest.command("blockdev-change-medium", device="floppy1", format="raw",
                          filename=request.split()[1] + ".img", read_only_mode="read-only")
        guest.answer()
