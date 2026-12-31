# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's half of tpm_test.c.

The guest tells what it has seen. This script compares it with what went over
the wire at the software TPM, with digests that it computes, and with what
the TPM says when it is asked past QEMU and the guest.
"""

import hashlib
import zlib

PCR = 16


class Checks:
    def __init__(self, guest):
        self.guest = guest
        self.tpm12 = guest.variant == "tpm12"
        self.hash = hashlib.sha1 if self.tpm12 else hashlib.sha256
        self.pcr_value = bytes(self.hash().digest_size)
        self.backend = guest.connect("control").makefile("rw")

    def ask(self, line):
        self.backend.write(line + "\n")
        self.backend.flush()
        return self.backend.readline().strip()

    def pcr_read(self):
        """PCR 16, past QEMU."""
        if self.tpm12:
            command = f"00c10000000e00000015{PCR:08x}"
        else:
            command = "8001000000140000017e00000001000b03000001"
        response = bytes.fromhex(self.ask("tpm " + command))
        self.guest.require(response[6:10] == bytes(4), f"the TPM refuses PCR_Read: {response.hex()}")
        return response[-self.hash().digest_size:]

    # ---- the guest's requests: None is good, a text is what is wrong ----

    def arm(self, *how):
        return None if self.ask(" ".join(("arm", *how))) == "ok" else "no software TPM"

    def release(self):
        return None if self.ask("release") == "ok" else "no response was kept"

    def held(self):
        return None if self.ask("held") == "yes" else "the command has not reached the TPM"

    def stats(self, commands, cancels):
        """Counted from the previous call."""
        now = [int(n) for n in self.ask("stats").split()]
        new = [a - b for a, b in zip(now, getattr(self, "before", now))]
        self.before = now
        return None if new == [int(commands), int(cancels)] else f"{new[0]} commands, {new[1]} cancelled"

    def mark(self):
        self.before = [int(n) for n in self.ask("stats").split()]

    def wire(self, *want):
        """Length and CRC-32 of the last command and of its response."""
        messages = [bytes.fromhex(m) for m in self.ask("last").split()]
        have = [f"{len(m)}:{zlib.crc32(m):08x}" for m in messages]
        return None if have == list(want) else f"on the wire {' '.join(have)}"

    def digest(self, seed, size, value):
        want = self.hash(self.guest.pattern(int(seed), 0, int(size))).hexdigest()
        return None if value == want else f"expected {want}"

    def extend(self, seed):
        self.pcr_value = self.hash(
            self.pcr_value + self.guest.pattern(int(seed), 0, len(self.pcr_value))).digest()

    def pcr(self, value):
        have = self.pcr_read()
        if have != self.pcr_value:
            return f"the TPM has {have.hex()}, not {self.pcr_value.hex()}"
        return None if value == have.hex() else f"the TPM has {have.hex()}"


REQUESTS = ("arm", "release", "held", "stats", "mark", "wire", "digest", "extend", "pcr")


def drive(guest):
    checks = Checks(guest)
    while True:
        what, *args = guest.request("(.*)")[1].split()
        if what == "end":
            guest.answer("ok")
            return
        guest.require(what in REQUESTS, f"request {what}")
        wrong = getattr(checks, what)(*args)
        if what in ("wire", "digest", "pcr") and not wrong:
            guest.passed(" ".join((what, *args)))
        guest.answer(wrong or "ok")
        if wrong and guest.variant == "altered":
            guest.wait_for("FAIL: tpm.*")
            return
