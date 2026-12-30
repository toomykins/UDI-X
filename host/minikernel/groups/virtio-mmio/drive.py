# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The other end of the network: check each frame and answer with another."""

import socket

FRAMES = 60


def drive(guest):
    wire = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    wire.settimeout(30)
    wire.bind("host")
    guest.request("frames")
    guest.answer()
    for number in range(FRAMES):
        frame = wire.recv(65536)
        size = 60 + number * 24
        head = bytes.fromhex("020000000001 5254004d4b01 88b5") + bytes([number])
        guest.require(frame == head + guest.pattern(100 + number, 0, size - len(head)),
                      f"frame {number} of {size} bytes: {len(frame)} arrived, or other data")
        head = head[6:12] + head[:6] + head[12:]
        wire.sendto(head + guest.pattern(200 + number, 0, size - len(head)), "qemu")
    guest.passed(f"{FRAMES} frames of 60 to {size} bytes as the guest sent them")
