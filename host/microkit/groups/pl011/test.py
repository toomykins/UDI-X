# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's side of the pl011 test: the other end of the wire. client.c is the
other side and has the same steps."""

QEMU_ARGS = ["-chardev", "socket,id=wire,path=wire,server=on,wait=off",
             "-serial", "chardev:wire"]
TIMEOUT = 100

# What must go wrong with each fault. build.sh gives the name to the C code as
# FAULT_NAME, except for `irq' (another interrupt number) and `in' (below).
FAULTS = {
    "out": r"the bytes from 113 on differ from what the client sent",
    "in": r"client: FAIL: byte 1000 from the wire is wrong",
    "irq": r"client: FAIL: only 0 interrupts",
    "timer": r"client did not say 'client: ready for round 1'",
    "idle": r"client: FAIL: only 0 requests were outstanding",
}

ROUNDS = 2
SIZES = (1, 15, 16, 17, 64, 1000, 2048)
UART, UART_IRQ = 0x09000000, 33
MASK = 0x38         # UARTIMSC
FIFO = 16


def run(guest):
    wire = guest.start()
    guest.wait_log("client", "client: ready for round 1")
    kernel_text(guest, wire.take_all())
    # The second stack: the wait went back to Microkit and was resumed.
    guest.wait_log("uart", r"uart: a wait that began in init\(\) ended in notified\(\) .*")
    for number in range(1, ROUNDS + 1):
        if number > 1:
            guest.wait_log("client", f"client: ready for round {number}")
        wire.send(b"G")
        transfers(guest, wire, 2 * number)
        guest.wait_log("client", r"client: a break of 100 ms took \d+ ms")
        unbound(guest, wire, 2 * number)
    guest.wait_log("client", r"client: unbound during a break after \d+ ms and \d+ waits .*")
    interrupts(guest)
    guest.wait_log("client", "client: done, .*")
    mask, = guest.words(UART + MASK)
    guest.require(mask == 0, f"UARTIMSC is {mask:#x} after the unbind")
    guest.passed("the UART's interrupts are off after the unbind")


def kernel_text(guest, text):
    """The debug kernel prints on the driver's UART before the PDs run."""
    if guest.config == "debug":
        guest.require(b"Booting all finished, dropped to user space" in text,
                      "this is not the debug kernel")
    else:
        guest.require(text == b"", f"the release kernel printed {text[:60]!r}")
    guest.passed(f"{len(text)} bytes from the {guest.config} kernel before the test")


def transfers(guest, wire, seed):
    at = 0
    for size in SIZES:
        got = wire.take(size)
        guest.require(got == guest.pattern(seed, at, size),
                      f"the bytes from {at} on differ from what the client sent")
        data = bytearray(guest.pattern(seed + 1, at, size))
        if guest.fault == "in" and at <= 1000 < at + size:
            data[1000 - at] ^= 4
        wire.send(data)
        at += size
    guest.wait_log("client", rf"client: {at} bytes each way, those from the wire are right")
    guest.wait_log("client", r"client: \d+ interrupts for them")
    guest.passed(f"{at} bytes from the client and {at} to it, all as expected")


def unbound(guest, wire, seed):
    """What the wire carried is the start of what the client queued. The driver may
    count what was still in the FIFO, but nothing more."""
    guest.wait_log("client", r"client: unbound with \d+ requests outstanding, .*")
    counted = int(guest.wait_log("client", r"client: (\d+) bytes sent before the unbind")[1])
    got = wire.take_all()
    guest.require(got and got == guest.pattern(seed, 0, len(got)),
                  "the bytes sent before the unbind differ")
    guest.require(len(got) <= counted <= len(got) + FIFO,
                  f"the driver counted {counted} bytes, and {len(got)} are on the wire")
    guest.passed(f"{len(got)} bytes on the wire before the unbind, {counted} counted")


def interrupts(guest):
    """The count of the driver's PD against that of QEMU's interrupt controller."""
    counted = int(guest.wait_log("client", r"client: (\d+) interrupts in all, .*")[1])
    seen = guest.acknowledged(UART_IRQ)
    guest.require(counted == seen, f"the PD counted {counted} interrupts, QEMU {seen}")
    guest.passed(f"QEMU's interrupt controller also counted {seen} interrupts of the UART")
