# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
"""The host's half of the variants `unplug' and `cards'."""
from pathlib import Path
import struct
import sys

sys.path.insert(0, str(Path(__file__).parent))
import redir_card  # noqa: E402
from wave_check import noise  # noqa: E402

FRAMES = 12 * 1024


def unplug(guest):
    """Pull the sound card out while it plays, and plug it in again."""
    guest.request("unplug")
    guest.command("device_del", id="sound")
    guest.event("DEVICE_DELETED")
    guest.answer()
    guest.request("plug")
    guest.command("device_add", driver="usb-audio", id="sound", bus="hc.0", audiodev="snd")
    guest.answer()


def signal(seed, channels, sample):
    """What the guest plays: 11000 frames of noise, then silence."""
    out = bytearray()
    for frame in range(FRAMES):
        for channel in range(channels):
            value = noise(seed, frame, channel) if frame < 11000 else 0
            if sample == 3 and value:
                value = value * 256 | (frame * 5 + channel) & 0xFF
            out += struct.pack("<i", value)[:sample]
    return bytes(out)


def check_stream(card, alt, rate, channels, sample, seed):
    """Every byte of the last stream, and the size of each of its packets."""
    got_alt, got_rate, packets = card.streams[-1]
    # alternate setting 4 has a single rate, which nobody needs to set
    if (got_alt, got_rate) != (alt, None if alt == 4 else rate):
        raise RuntimeError(f"alternate setting {got_alt} at {got_rate} Hz")
    data = b"".join(packets)
    want = signal(seed, channels, sample)
    size = channels * sample
    for i, packet in enumerate(packets):
        frames = (i + 1) * rate // 1000 - i * rate // 1000
        if len(packet) != frames * size:
            raise RuntimeError(f"packet {i} has {len(packet)} bytes, not {frames} frames")
    if data[:len(want)] != want or any(data[len(want):]):
        at = next((i for i, (a, b) in enumerate(zip(data, want)) if a != b), len(data))
        raise RuntimeError(f"{rate} Hz: byte {at} of {len(want)} is wrong")
    # up to eight transfers of eight packets were under way at the end
    if len(data) > len(want) + 64 * (rate // 1000 + 1) * size:
        raise RuntimeError(f"{rate} Hz: {len(data) - len(want)} bytes too many")


def cards(guest):
    card = None
    while True:
        words = guest.request("(.*)", 60)[1].split()
        if words[0] == "card":
            card = redir_card.Card(guest.connect("card"), redir_card.function(),
                                   volume=words[1] != "novolume")
            card.plug()
        elif words[0] == "broken":
            card = redir_card.Card(guest.connect("card"), redir_card.broken(int(words[1])),
                                   strict=False)
            card.plug()
            card.wait(lambda: card.configured, "not configured")
        elif words[0] == "controls":
            if (card.volume, card.mutes) != (-1024, {1: 1, 2: 0}):
                raise RuntimeError(f"volume {card.volume}, mutes {card.mutes}")
        elif words[0] == "closed":
            card.wait(lambda: card.alt == 0, "still open")
        elif words[0] == "lose":
            card.lose = int(words[1])
        elif words[0] == "played":
            alt, rate, channels, sample, seed = map(int, words[1:])
            card.wait(lambda: card.alt == 0, "still open")
            check_stream(card, alt, rate, channels, sample, seed)
            guest.passed(f"{len(card.streams[-1][2])} packets at {rate} Hz, "
                         f"{channels} channels of {8 * sample} bits, are what the guest played")
        elif words[0] == "unplug":
            card.unplug()
        elif words[0] != "end":
            raise RuntimeError(f"unknown request {words}")
        guest.answer()
        if words[0] == "end":
            return


def drive(guest):
    {"unplug": unplug, "cards": cards}[guest.variant](guest)
