# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""Look into the first card's core from outside the guest.

The guest has unbound its driver from that card and only enabled core 0. The
driver under test runs on the other card.
"""

RX_STATUS, RX_DATA = 0x68, 0x6C
LENGTHS = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


def words(ident, flags, data, length):
    """A frame as the data sheet, chapter 4, lays it out in a buffer.

    flags are of can_gio.h, bits 30 and 31 of ident also.
    """
    remote = bool(ident >> 30 & 1)
    form = LENGTHS.index(length) | remote << 5 | (ident >> 31) << 6
    form |= (flags & 1) << 7 | (flags >> 1 & 1) << 9 | (flags >> 2 & 1) << 10
    ident = ident & 0x1FFFFFFF if ident >> 31 else (ident & 0x7FF) << 18
    if remote:
        data = b""
    data += bytes(-len(data) % 4)
    return [form, ident, 0, 0] + [int.from_bytes(data[i:i + 4], "little")
                                  for i in range(0, len(data), 4)]


def drive(guest):
    if guest.variant:
        return
    # What the driver has sent, read from the receive buffer.
    match = guest.request(r"sent ([0-9a-f]+)((?: [0-9a-f]+:\d+:\d+:\d+)+)", 90)
    core = int(match[1], 16)
    frames = match[2].split()
    waiting = guest.words(core + RX_STATUS)[0] >> 4 & 0x7FF
    guest.require(waiting == len(frames), f"{waiting} of {len(frames)} frames in the buffer")
    for frame in frames:
        ident, length, flags, seed = frame.split(":")
        length, flags = int(length), int(flags)
        want = words(int(ident, 16), flags, guest.pattern(int(seed), 0, length), length)
        form = guest.words(core + RX_DATA)[0]
        got = [form & 0x7FF] + [guest.words(core + RX_DATA)[0]
                                for _ in range(form >> 11 & 0x1F)]
        # The model stores data words with a remote request, hardware does not.
        guest.require(got[:len(want)] == want and
                      (len(got) == len(want) or int(ident, 16) >> 30 & 1),
                      f"frame {frame}: {got} instead of {want}")
    guest.passed(f"{len(frames)} frames as expected in the other card's buffer")
    guest.answer()

    # Frames for the guest to put into the transmit buffer by hand.
    count = 0
    for ident, flags, length in ((0x5A5, 0, 7), (0x9ABCDEF0, 0, 8), (0x155, 3, 64),
                                 (0x8000BEEF, 5, 24), (0x40000321, 0, 5), (0x7FF, 1, 0)):
        count += 1
        data = guest.pattern(700 + count, 0, length)
        guest.request("frame")
        guest.answer(" ".join(f"{w:x}" for w in words(ident, flags, data, length)))
        got = guest.request("got ([0-9a-f]+)")[1]
        size = 72 if flags & 1 else 16
        body = b"" if ident >> 30 & 1 else data
        want = (ident.to_bytes(4, "little") + bytes([length, flags, 0, 0]) + body)
        want += bytes(size - len(want))
        guest.require(got == want.hex(), f"frame {ident:x}: {got} instead of {want.hex()}")
        guest.answer()
    guest.request("frame")
    guest.answer("0")
    guest.passed(f"{count} frames made by the host reached the driver")
