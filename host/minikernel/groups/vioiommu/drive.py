# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Look at the guest's memory and at QEMU's record of the IOMMU's work."""

import re

PAGE = 4096


def drive(guest):
    def trace(kind):
        text = (guest.run / "trace.log").read_text()
        return re.findall(rf"^virtio_iommu_{kind} (.*)$", text, re.M)

    def requests():
        return sum(len(trace(kind)) for kind in ("attach", "detach", "map", "unmap", "set_config"))

    mapped = 0
    while True:
        words = guest.request("(.*)")[1].split()
        if words[0] == "end":
            guest.answer()
            return
        if words[0] == "requests":
            # How many QEMU has seen. The guest compares before and after.
            guest.answer(str(requests()))
        elif words[0] == "mapped":
            domain, start, end, physical, flags = (int(w, 16) for w in words[1:])
            line = (f"domain={domain} virt_start={start:#x} virt_end={end:#x} "
                    f"phys_start={physical:#x} flags={flags}")
            guest.require(line in trace("map"), f"QEMU has no mapping {line}")
            guest.answer()
            mapped += 1
            if guest.variant == "narrow" and mapped == 4:
                guest.wait_for("FAIL: iommu translation: .*")
        elif words[0] == "memory":
            # The endpoint wrote these bytes to physical memory.
            seed, start, *pages = (int(w, 16) for w in words[1:])
            data = b"".join(guest.memory(page, PAGE) for page in pages)
            want = b"\xee" * start + guest.pattern(seed, 0, PAGE)
            want += b"\xee" * (len(data) - len(want))
            guest.require(data == want, f"wrong data in RAM at {pages}")
            guest.passed(f"{PAGE} bytes in RAM where the mappings say, and nothing next to them")
            guest.answer()
        elif words[0] == "fault":
            reason, flags, endpoint, address = (int(w, 16) for w in words[1:])
            line = f"FAULT reason={reason} flags={flags} endpoint={endpoint} address ={address:#x}"
            guest.require(trace("report_fault")[-1] == line, f"QEMU's last fault is not {line}")
            guest.answer()
        elif words[0] == "resets":
            guest.answer(str(len(trace("device_reset"))))
        else:
            raise AssertionError(f"request {words}")
