# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The far end of the console, and QEMU's view of each virtio device."""

NAMES = ["virtio-blk", "virtio-net", "virtio-rng", "virtio-scsi", "virtio-serial"]
SERIAL_BYTES = 8192        # as in test.c, like the seeds below
SERIAL_OUT, SERIAL_IN = 21, 22
FAULT_EXCHANGES = 7 + 2 * 2    # broken_devices() in test.c


def devices(guest):
    """What x-query-virtio-status says about the five devices, by name."""
    found = {}
    for device in guest.command("x-query-virtio"):
        found[device["name"]] = guest.command("x-query-virtio-status", path=device["path"])
    guest.require(sorted(found) == NAMES, f"virtio devices {sorted(found)}")
    return found


def status(device):
    return {text.split(":")[0] for text in device["status"]["statuses"]}


def features(device):
    guest_features = device["guest-features"]
    return {text.split(":")[0] for text in guest_features["transports"]}


class Console:
    """Both ends continue their streams from one exchange to the next."""

    def __init__(self, guest):
        self.guest, self.at = guest, 0
        self.sock = guest.connect("port")
        self.timeout = self.sock.gettimeout()

    def drain(self):
        """Drop what the guest sent while it was not checked."""
        self.sock.setblocking(False)
        try:
            while self.sock.recv(65536):
                pass
        except BlockingIOError:
            pass
        self.sock.settimeout(self.timeout)

    def exchange(self):
        guest, start = self.guest, self.at
        data = bytearray(guest.pattern(SERIAL_IN, start, SERIAL_BYTES))
        if guest.variant == "corrupt":
            data[3000] ^= 1
        self.sock.sendall(data)
        if guest.variant == "corrupt":
            return                  # the guest stops there
        got = b""
        while len(got) < SERIAL_BYTES:
            part = self.sock.recv(SERIAL_BYTES - len(got))
            guest.require(part, "the console was closed")
            got += part
        guest.require(got == guest.pattern(SERIAL_OUT, start, SERIAL_BYTES),
                      f"console: wrong data after byte {start}")
        self.at += SERIAL_BYTES
        guest.passed(f"console bytes {start} to {self.at - 1} both ways")


def drive(guest):
    if guest.variant == "legacy-only":
        # SeaBIOS has started some of them, so the status need not be zero.
        guest.request("before")
        before = devices(guest)
        guest.answer()
        guest.request("after")
        guest.require(devices(guest) == before, "a legacy-only device has changed")
        guest.passed("no driver touched a legacy-only device")
        guest.answer()
        return

    console = Console(guest)
    if guest.variant == "faults":
        # The guest works each console once per round and round each fault.
        for _ in range(FAULT_EXCHANGES):
            guest.request("serial")
            console.drain()
            guest.answer()
            console.exchange()
        return
    if guest.variant != "corrupt":
        guest.request("running")
        for name, device in devices(guest).items():
            guest.require("VIRTIO_CONFIG_S_DRIVER_OK" in status(device) and
                          "VIRTIO_CONFIG_S_FEATURES_OK" in status(device) and
                          "VIRTIO_CONFIG_S_FAILED" not in status(device),
                          f"{name}: status {status(device)}")
            guest.require("VIRTIO_F_VERSION_1" in features(device),
                          f"{name}: driver features {features(device)}")
        guest.passed("five running devices with VIRTIO_F_VERSION_1")
        guest.answer()
    guest.request("serial")
    guest.answer()
    console.exchange()
    if guest.variant == "corrupt":
        return
    guest.request("serial")
    guest.answer()
    console.exchange()
    guest.request("unbound")
    for name, device in devices(guest).items():
        guest.require(not status(device), f"{name}: status {status(device)}")
    guest.passed("five devices reset by the unbind")
    guest.answer()
