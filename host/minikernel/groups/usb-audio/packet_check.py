#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""host/minikernel/groups/usb-audio/packet_check.py -- check QEMU's USB capture.

    packet_check.py FILE [sample|packet]

QEMU's mixer garbles more than two channels, so the WAV file says nothing about
them. This looks at the packets that reached the sound card instead (the usb
device property pcap, in the format of Linux' usbmon). QEMU records the length
of each packet, but only its first 256 bytes: 16 or 21 of 48 frames. With a
second argument one recorded sample is changed first, or one packet dropped.
"""
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from wave_check import noise  # noqa: E402

RECORDED = 256
SET_INTERFACE = b"\x01\x0b"
SET_VOLUME = b"\x21\x01"
# Alternate setting, channels, seed, frames of noise and with the silence, in the
# order of the test. The others have silence only, or no packet.
STREAMS = ((1, 2, 0, 0, 0), (2, 6, 0, 0, 0), (3, 8, 1, 20001, 24 * 1024),
           (2, 6, 2, 9001, 14 * 777), (1, 2, 0, 0, 0))


# The test asks for +8 dB on channels 1 and 2 and for 0 dB on the others. The
# nearest step from the device's minimum is 9/256 dB for these.
VOLUMES = [2048] * 2 + [9] * 6


def die(text):
    sys.exit("packets: " + text)


def records(data):
    """(type, transfer type, endpoint, status, length, setup, data) of each record"""
    if data[:4] != bytes.fromhex("d4c3b2a1") or data[20:24] != bytes([220, 0, 0, 0]):
        die("no usbmon capture")
    at = 24
    while at < len(data):
        size = int.from_bytes(data[at + 8:at + 12], "little")
        head = data[at + 16:at + 80]
        status, length = struct.unpack("<iI", head[28:36])
        yield chr(head[8]), head[9], head[10], status, length, head[40:48], data[at + 80:at + 16 + size]
        at += 16 + size


def read(path):
    """[alternate setting, volumes set, packets] for each stream"""
    streams, stream = [], None
    volumes = {}
    for kind, transfer, endpoint, status, length, setup, data in records(Path(path).read_bytes()):
        if status:
            die(f"status {status} on endpoint {endpoint}")
        if kind != "S":
            continue
        if transfer == 0:
            if endpoint != 1 or stream is None:
                die(f"packet for endpoint {endpoint} outside a stream")
            stream[2].append((length, data))
        elif setup[:2] == SET_INTERFACE:
            stream = [setup[2], volumes, []] if setup[2] else None
            if stream:
                streams.append(stream)
        elif setup[:2] == SET_VOLUME and setup[3:6] == bytes([2, 0, 2]):
            volumes[setup[2]] = int.from_bytes(data[:2], "little", signed=True)
            if stream:
                stream[1] = dict(volumes)
    return streams


def main(path, fault=None):
    streams = read(path)
    if [s[0] for s in streams] != [s[0] for s in STREAMS]:
        die(f"alternate settings {[s[0] for s in streams]}")
    if fault == "sample":
        length, data = streams[2][2][123]
        streams[2][2][123] = length, data[:77] + bytes([data[77] ^ 1]) + data[78:]
    elif fault == "packet":
        del streams[2][2][99]
    for (_, volumes, packets), (alt, channels, seed, frames, total) in zip(streams, STREAMS):
        if frames and [volumes.get(c + 1) for c in range(channels)] != VOLUMES[:channels]:
            die(f"alternate setting {alt}: volumes {volumes}")
        for i, (length, data) in enumerate(packets):
            want = b"".join(
                struct.pack("<h", noise(seed, f, c) if f < frames else 0)
                for f in range(48 * i, 48 * i + 48) for c in range(channels))
            if length != len(want) or data != want[:RECORDED]:
                die(f"alternate setting {alt}: packet {i} of {length} bytes is wrong")
        if frames and not total <= 48 * len(packets) < total + 9 * 48:
            die(f"alternate setting {alt}: {len(packets)} packets")
        print(f"packets: alternate setting {alt}: {len(packets)} of {96 * channels} bytes")


if __name__ == "__main__":
    main(*sys.argv[1:])
