# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""
Ralink RT3070 revision 0201, the station build, against OpenBSD's if_run.c.

The driver is no port of if_run.c, only parts follow it. So states are compared and
not the order of accesses, see host/portcmp/states.py. The adapter here is a model
made from both drivers and not a recording: that both leave the same state in it
does not show that an adapter works with it.
"""
import struct
from pathlib import Path

NAME = "udi_rt3070usb"
BUS, CLASS, DECODE = "usb", "wlan", "registers.c"
BUILD, COMPARE = "station.txt", "states"
DIRECTORY = Path(__file__).resolve().parent
ORIGINAL = {
    "directory": "openbsd-4c5aa40da527",
    "address": "https://raw.githubusercontent.com/openbsd/src/4c5aa40da527/",
    "compile": ["sys/dev/usb/if_run.c", "sys/net80211/ieee80211_amrr.c"],
    "files": {
        "sys/dev/usb/if_run.c":
            "cd4efa4922f2413aebe3c103cd8dc8d425f4f64b632203997df11f1e95ad1bb1",
        "sys/dev/usb/if_runvar.h":
            "1868600c585470336c439655ef7c126c85869152d456b95e4b1548dd5c23f4ab",
        "sys/dev/ic/rt2860reg.h":
            "144e4eb4abd0cb275b60918f41cb3d31012d01018f5b8287186be6b7daeb22ee",
        "sys/dev/usb/usb.h":
            "5f51819a0616eba09afcf53710995ad1a1281232ab6f84a427898d7afa11423e",
        "sys/dev/usb/usbdevs":
            "4019a9aef627f5ac76e5945c876ba8418e969bdef7f0625c261bc3bfc4e730f8",
        "sys/dev/usb/usbdi.h":
            "af9780417e273bc7dc0c5af3e643bf27e16fe262e5ec3dbef54d6a636f19cc66",
        "sys/dev/usb/usbdi_util.h":
            "ccfc144f164aeabe3df86cbb5c5a3e716552456447699c982321ce67992c9e2a",
        "sys/dev/usb/usbdivar.h":
            "894fe32a381492f2eea2dab570a079b6f93041cced72bca63fff914811885235",
        "sys/net/if_media.h":
            "b9ac532c1cd615e375bc306059552c920dbda3ed4f8602e8345ccdae12078dcc",
        "sys/net80211/ieee80211.h":
            "8f5b3b7383547f758ef183da5eebbb49ffbbc94967d647c7c927e3bdd2342554",
        "sys/net80211/ieee80211_amrr.c":
            "ff9067e24fa034ddf18b47f2c2d7603e1055694742ce2a236157e821eb7818f2",
        "sys/net80211/ieee80211_amrr.h":
            "869fd98e42fc7fc10061c8208611b63a6cbf3dcb364c36b4dee29723704c5129",
        "sys/net80211/ieee80211_crypto.h":
            "a06112c65e182778f343fe61bd593ecd4292d7f03c86eefa5820f4bfd77768fb",
        "sys/net80211/ieee80211_ioctl.h":
            "7d204e783daaa55bed4f2677e50777a4830efaa325c9e80dcc2db564afc01614",
        "sys/net80211/ieee80211_node.h":
            "d9f005e00b99edaa4970abc05d20bbc1e57549747e63c9a8990937c1d327027d",
        "sys/net80211/ieee80211_priv.h":
            "a3a439c6dba70b862da6f8f38dc8ade063a5aa25a12e2257f6fdc4fab7e69563",
        "sys/net80211/ieee80211_proto.h":
            "e9fea25cafbf3f046ea07e06d05ff2e212aa18776f826cfe472a771b5666f4bf",
        "sys/net80211/ieee80211_ra.h":
            "a45e13171a9f60bf9f5768d417f3cda4b0a3bb9cd7bb6603415f54a854a16dd9",
        "sys/net80211/ieee80211_ra_vht.h":
            "2f02c9dd8e8dc52d079d7b86c71e05b3fdb323e5bf61bc444d1734f8625a7558",
        "sys/net80211/ieee80211_radiotap.h":
            "f0b5a1491820a6281bcf2fb9ac68a4c70229f00f5b28363143083b8f7d1137e6",
        "sys/net80211/ieee80211_var.h":
            "ed86e43380ddb9675cc9cb2c2d4a93c4216b951a5a36db0e9525ed600540912c",
        "sys/sys/queue.h":
            "a2abb97bd570e63c6f547174d2557d5d8c640bd669c61efdfd20d707e7a8dd13",
        "sys/sys/tree.h":
            "cbbe65854ef9ee5ec400aa4127c4d87f0a4ed27e699cbdbe92d7db005842f793",
    },
}
CONSTANTS, CONSTANTS_LEFT_OUT = [], set()	# the driver has numbers and no names for registers
DEVICE_TABLE, IDS_LEFT_OUT = None, set()

# ---- the adapter ----------------------------------------------------------------------

CHIPS = ["0201"]
SPEED = 2


def usb_ids(chip):
    return 0x0DB0, 0x871B


def endpoints(speed):
    return [(0x81, 2, 512, 0), *((e, 2, 512, 0) for e in range(1, 7))]


def rom(**fields):
    """512 bytes as if_run.c and the driver read them. No adapter's contents: the address is made up."""
    b = bytearray(b"\xff" * 512)
    b[0:4] = bytes.fromhex("70300101")
    b[4:10] = bytes.fromhex("020000000002")
    b[52:54] = bytes.fromhex("1105")			# RF3020, one chain each way
    b[54:56] = bytes.fromhex("0000")			# no external amplifier
    b[58] = 0x1B					# frequency offset
    b[68] = 0x0B					# gain of the LNA
    b[70:72] = bytes.fromhex("fe00")			# signal strength offset
    b[72] = 0x04					# transmit mixer
    for channel in range(14):
        b[82 + channel] = 8 + channel // 3
    for rate in range(5):
        b[222 + 4 * rate:226 + 4 * rate] = struct.pack("<I", 0x66668888 - 0x1111 * rate)
    b[240:242] = b"\xff\xff"			# the end of the last rate is where the BBP values begin
    for at, value in fields.get("bytes", {}).items():
        b[at] = value
    return bytes(b)


def device(initial=(), **fields):
    lines = ["space REG", "space BBP", "space RF", "space ROM", "space AIR", "set AIR 0000 4 ffffffff 00000000"]
    contents = rom(**fields)
    lines += [f"fix ROM {at:04x} 4 ffffffff {struct.unpack_from('<I', contents, at)[0]:08x}" for at in range(0, 512, 4)]
    values = {0x1000: 0x30700201, 0x0400: 0x00002080, 0x0580: 0x80008800, 0x0208: 0, 0x1200: 0, 0x1004: 0,
              0x101C: 0, 0x0500: 0, 0x7010: 0, 0x02A0: 0, 0x1718: 0, **{a: 0 for a in range(0x1700, 0x1718, 4)}}
    lines += [f"set REG {a:04x} 4 ffffffff {v:08x}" for a, v in {**values, **dict(initial)}.items()]
    # What each driver waits for in the BBP and RF chips.
    lines += ["set BBP 0000 1 ff 2a", "set BBP 0037 1 ff 00", "set RF 0016 1 01 00", "set RF 001e 1 80 00"]
    return lines


def firmware():
    """Two parts of 4096 bytes, the second for USB, each with the check sum that the loaders want. No code."""
    def part(first):
        body = bytes((first + i * 7) & 0xFF for i in range(4094))
        crc = 0xFFFF
        for byte in body:
            crc ^= byte
            for _ in range(8):
                crc = crc >> 1 ^ (0x8408 if crc & 1 else 0)
        return body + struct.pack("<H", crc)
    return part(1) + part(2)


# ---- frames ------------------------------------------------------------------------------

def sent(endpoint, transfer):
    """A bulk OUT transfer: TXD, TXWI, frame, padding."""
    length, _, flags = struct.unpack_from("<HBB", transfer)
    wi_flags, txop, phy, xflags, wcid, size, iv, eiv = struct.unpack_from("<BBHBBHII", transfer, 4)
    size, number = size & 0xFFF, size >> 12
    header = 26 if transfer[20] & 0x88 == 0x88 else 24
    pad = header & 2
    frame = transfer[20:20 + header] + transfer[20 + header + pad:20 + pad + size]
    return {
        "endpoint": endpoint, "descriptor flags": f"{flags:02x}", "descriptor length": length,
        "wi flags": f"{wi_flags:02x}", "txop": txop, "rate": f"{phy >> 14}/{phy & 127}", "phy bits": f"{phy & 0x3f80:04x}",
        "acknowledge": xflags & 1, "xflags": f"{xflags & 0xfe:02x}", "wcid": wcid, "length": size, "number": "yes" if number else "no",
        "iv": f"{iv:x} {eiv:x}", "duration": struct.unpack_from("<H", frame, 2)[0], "header": (frame[:2] + frame[4:header]).hex(),
        "body": frame[header:].hex(), "after": f"{len(transfer) - 20 - pad - size} bytes",
    }


def received(frame, rng, flags=0, phy=0x4000, rssi=0x30, cut=None, length=None):
    """A bulk IN transfer: RXINFO, RXWI, frame, RXD. flags: in RXD. cut: so many bytes are missing."""
    header = 26 if frame[0] & 0x88 == 0x88 else 24
    body = frame[:header] + (b"\0\0" if header == 26 else b"") + frame[header:]
    flags |= 1 << 14 if header == 26 else 0		# L2PAD
    body += b"\0" * (-len(body) % 4)
    size = len(frame) if length is None else length
    wi = struct.pack("<BBHHHBBBBBBBB", 0xFF, 0, size, 0, phy, rssi, 0, 0, 0, 40, 0, 0, 0)
    data = struct.pack("<HH", len(wi) + len(body), 0) + wi + body + struct.pack("<I", flags)
    return data[:len(data) - cut] if cut else data


# What received() can do beside a good frame: each rate, and what no driver may pass on.
RECEIVED = [
    *({"phy": rate} for rate in range(4)), *({"phy": rate} for rate in (8, 9, 10, 11)),
    *({"phy": 0x4000 | rate} for rate in range(8)), {"rssi": 0}, {"rssi": 255},
    {"flags": 1 << 8}, {"flags": 1 << 9}, {"flags": 1 << 7}, {"flags": 1 << 4}, {"length": 2000}, {"length": 0},
    {"cut": 4}, {"cut": 40}, {"cut": 90},
]
AIR = {
    "silent": ["set AIR 0000 1 ff 01"],
    "slow": ["set AIR 0000 1 ff 02"],
    "without reports": ["set AIR 0000 1 ff 03"],
}
REPORT = "REG 1718 r"
LATER_READS = {"of a report": REPORT, "of the counters": "REG 170c r"}
LATE = {
    "without calibration": {"initial": ()},
    "with an external amplifier": {"bytes": {54: 0x04}},
    "with an empty ROM": {"bytes": {72: 0xFF, 70: 0xFF, 71: 0xFF, 68: 0xFF, **{a: 0xFF for a in range(82, 96)}}},
    "with BBP values in the ROM": {"bytes": {240: 0x33, 241: 105, 242: 0x0A, 243: 91}},
}

# ---- what is compared ----------------------------------------------------------------------

WIDTH = {"BBP": 1, "RF": 1}
BLOCKS = {"REG": [("firmware", 0x3000, 0x4000), ("pair keys", 0x4000, 0x6000), ("wcid", 0x1800, 0x2000),
                  ("counters", 0x6000, 0x6800), ("attributes", 0x6800, 0x6C00), ("shared keys", 0x6C00, 0x7010)]}
# Ways to something else, where the last access is no state: RF, fuses, BBP and the mailbox.
NO_STATE = {("REG", a) for a in (0x500, 0x580, 0x101C, 0x404, 0x7010, 0x7014, 0x701C, 0x7024, 0x7028)}

QUEUE = [
    ("0214", "00002273", "00002373"), ("0218", "00002344", "00002444"), ("021c", "000034aa", "00003aaa"),
    ("0224", "00300060", "00300000"), *((register, "-", "000a4300") for register in ("1300", "1304", "1308", "130c")),
]
INTENDED = [
    # Ranked by how well each explains the link that is lost after one or two minutes. None is proven: that takes the
    # adapter. "to check" is for the AC100, see "Which cause" in the driver's PROVENANCE.md.
    {"name": "transmit reports", "rank": 3,
     "why": "For its rate control the original reads the counters 170c to 1714 every second and nothing for a single frame. The "
            "port reads 1718 after each frame until it has the report, up to 200 times, and the next frame waits for that. Its "
            "client hears of 0 or 1 repeats, and not how many.",
     "check": "the rates and outcomes in the log before the link goes, and whether 'no reports on sent frames' is there",
     "key": "registers", "original": r"-|R REG 170c\.12( fails)?", "ported": r"-|R REG 1718\.4( fails)?"},
    # With number 0 there is no report either, so each of the 400 has to have one.
    {"name": "number of each of 400 frames", "rank": 3, "must": True, "where": "^400 frames: tx ", "why": "see the next one",
     "key": r"frame \d+ number", "original": "no", "ported": "yes"},
    {"name": "number of a sent frame", "rank": 3, "why": "What 1718 names the frame by. The original leaves it 0 and gets no reports.",
     "key": r"frame \d+ number", "original": "no", "ported": "yes"},
    {"name": "queue", "rank": 4,
     "why": "The original sends best effort on the first bulk OUT endpoint, which is queue 0. The port takes the third, as Linux "
            "does. It gives queue 2 the values that the original has for queue 0, in 0214 to 0224 and in 1308.",
     "check": "bits 16 to 23 of 0438 in the watch log: whether frames wait in queue 2 when the link goes",
     "key": r"frame \d+ endpoint", "original": "1", "ported": "3"},
    *({"name": f"values of the queue, {register}", "rank": 4, "must": True, "where": ": mark ", "key": f"REG {register}",
       "why": "see above. The original leaves 1300 to 130c alone as long as there is no WMM.",
       "original": original, "ported": ported} for register, original, ported in QUEUE),
    {"name": "antenna", "rank": 5,
     "why": "The original selects the main antenna of a device with one chain, by command 73 and in 0228. The port leaves it as it "
            "is. Not changed without the adapter: it decides what is radiated.",
     "check": "0228 and the signal strength of the network, at the start and when the link goes",
     "key": "REG 0228", "ported": "-"},
    {"name": "timers of the beacon", "rank": 6,
     "why": "Once associated the original runs the TSF and beacon timers of 1114 at the network's interval. The port writes the "
            "interval of 100 once and starts no timer: it offers no TSF_SYNC and no power save.",
     "check": "1114 and 111c (TSF) in the watch log: whether the chip's time follows the network's without the timers",
     "key": "REG 1114", "ported": "00000640"},
    {"name": "entry of the access point", "rank": 7,
     "why": "The original gives the access point an entry in the table at 1800 and names it in each data frame. The port's table "
            "stays empty. Bit 7 of the receive filter drops duplicates, and nobody has checked how it does that without an entry.",
     "check": "the lower half of 1708 in the watch log: frames dropped as duplicates while the link goes",
     "key": r"REG wcid|frame \d+ wcid", "ported": "2048 bytes, zero|255"},
    {"name": "keys in hardware", "rank": 8,
     "why": "The original has the chip encrypt with CCMP. In the port the client does it, so keys and packet numbers cannot be "
            "compared here.",
     "check": "the client's counts of frames that it could not decrypt, before and after a new group key",
     "key": r"REG (pair keys|counters)", "ported": "-"},
    {"name": "tables of keys", "rank": 8, "why": "see above. The port clears them when it starts.",
     "key": r"REG (shared keys|attributes)", "ported": r"1040 bytes, zero|1024 bytes, zero"},
    {"name": "keys are set", "rank": 8, "why": "see above", "key": "told", "where": ": key ", "original": "keys are set", "ported": "-"},
    {"name": "sequence numbers", "rank": 8, "why": "The original has the chip number the frames, the port takes the client's numbers.",
     "key": r"frame \d+ xflags", "original": "02", "ported": "00"},
    {"name": "WIV", "rank": 8, "why": "The port says that the encryption values are in the descriptor (and none is used), as Linux does.",
     "key": r"frame \d+ descriptor flags", "original": "04", "ported": "05"},
    # What hardly explains it.
    {"name": "duration", "why": "The original computes the duration field of a frame, the port sends what its client has put there.",
     "key": r"frame \d+ duration", "ported": "0"},
    {"name": "short preamble", "why": "The original sends 2, 5.5 and 11 Mbit/s with a short preamble where the network allows it.",
     "key": r"frame \d+ rate", "original": "0/(9|10|11)", "ported": "0/[123]"},
    {"name": "end of a transfer", "why": "The port adds 4 bytes where the original sends an empty packet.",
     "key": r"frame \d+ (after|followed by)", "original": "[4-7] bytes|an empty packet", "ported": r"8 bytes|9 bytes|1[01] bytes|-"},
    {"name": "slope of the filter", "why": "The original replaces 6 bits of RF 31 and the port 7, so an unknown bit 6 stays.",
     "key": "RF (24|31)", "where": "seed 2"},
    {"name": "burst size", "why": "The original keeps the bits 4 and 5 of 0208, which reads 0 on the AC100.",
     "key": "REG 0208", "original": "000000(75|70)", "ported": "000000(45|40)"},
    {"name": "receive aggregation", "why": "The original lets the chip put several frames into one bulk IN transfer. The port takes one.",
     "key": "REG 02a0", "original": "00e00280", "ported": "00c00280"},
    {"name": "band", "why": "The original changes the bits for the band in 132c. The port writes the whole register.",
     "key": "REG 132c", "where": "seed [12]", "ported": "00000004"},
    {"name": "second chain", "why": "RF 13 is the power of a second transmit chain, which the RT3070 has not.",
     "key": "RF 13", "ported": "-"},
    {"name": "block of RF 1", "why": "The port sets bit 0 of RF 1 as Linux does.", "key": "RF 1", "original": "f0", "ported": "f1"},
    {"name": "RF 25", "why": "3 and not 1, from Linux.", "key": "RF 25", "original": "01", "ported": "03"},
    {"name": "BBP 68", "why": "The port does not write it. What the chip has there after a reset is not known.",
     "check": "BBP 68 in the watch log: 0b is the original's value", "key": "BBP 68", "original": "0b", "ported": "-"},
    {"name": "gain of an empty ROM", "why": "The original takes ff as the gain of the LNA. The port takes 0.",
     "key": "BBP 6[2346]", "where": "empty ROM"},
    {"name": "beacons to send", "why": "042c and 1608 are for beacons of its own and for a holder of a TXOP.",
     "key": "REG (042c|1608)", "ported": "-"},
    {"name": "LED", "why": "The port leaves the light alone.", "key": "REG 102c", "ported": "-"},
    {"name": "commands at the start", "why": "The port loads the firmware when it is attached. The other commands are for the antenna "
                                             "(see there) and the light.",
     "key": "commands", "where": ": (attach|up)$", "original": "-|72 0000, 73 0001, 52 5555, 53 2221, 54 5627, 50 2001",
     "ported": "-|72 0000"},
    {"name": "commands to the light", "why": "see above", "key": "commands", "where": ": (join|down|detach|channel)",
     "original": "50 [026]001(, 50 [026]001)*", "ported": "-"},
    {"name": "register 1208", "why": "The port wakes the chip, which it does not know to be awake.", "key": "REG 1208", "original": "-",
     "ported": "00000000"},
    {"name": "fallback", "why": "The original writes 135c and 1360 when it is associated, the port at once.",
     "key": "REG (135c|1360)", "original": "-", "ported": "edcba988|00002100"},
    {"name": "amplifiers while down", "why": "The original leaves an amplifier pin on when the radio stops.", "must": True, "where": "mark down",
     "key": "REG 1328", "original": "00050302", "ported": "00050300"},
    {"name": "receiving during a change", "why": "The port ends its bulk IN transfer when it changes the channel or stops.",
     "key": "endpoints", "where": ": (channel|down|up)", "original": "-", "ported": "ABORT bulk IN"},
    {"name": "receiving at the end", "why": "The same. At an unplug the transfer ends by itself.", "key": "endpoints",
     "where": ": (down|unplug|detach)", "original": "ABORT bulk IN", "ported": "-"},
    {"name": "clearing after any error", "why": "The original clears an endpoint after a stall only. The port does it after each "
                                                "failed transfer, as udi_usbdi.h asks: a lost handshake leaves the data toggles "
                                                "of the two ends different.",
     "must": True, "key": "endpoints", "where": r"^(receive (error|timeout): in 81 \2|send (error|timeout): tx 22 .{44}1000)", "original": "-",
     "ported": "CLEAR_HALT bulk (IN|OUT)"},
    {"name": "clearing after errors in a row", "why": "The same.", "key": "endpoints",
     "where": "^(receive fails often|long frame (error|timeout): tx 22 )", "original": "-", "ported": "CLEAR_HALT bulk (IN|OUT)"},
    {"name": "part of a long frame", "must": True, "where": r"^long frame (error|timeout): tx 22 .{44}1000",
     "why": "After an error in a frame of more than one USB packet the original sends the next one. The port has the client start "
            "the radio again: what the adapter would send is not known.",
     "key": "told", "original": "errors 0 in 1 out", "ported": "the radio has to be started again; errors 0 in 1 out"},
    {"name": "unknown outcomes", "why": "The original has no outcome of a single frame.", "key": "told",
     "where": "^(air without reports|control of a report|reports again): ", "original": "-|errors 0 in 1 out",
     "ported": r"the outcome of 1 is not known"},
    {"name": "bad received frames", "why": "The original counts what it drops, the port does not.", "key": "told", "where": "^receiving",
     "original": "errors 1 in 0 out", "ported": "-"},
    {"name": "empty received frame", "why": "The original hands a frame without contents to its stack.", "key": "told",
     "where": "^receiving", "original": "rx ", "ported": "-"},
    {"name": "large received frame", "why": "The original has room for 2048 bytes.", "key": "told", "where": "^receiving",
     "original": "errors 1 in 0 out", "ported": "rx .{4000,}"},
    {"name": "frames without an answer", "why": "The original counts them as errors, the port reports each to its client.",
     "key": "told", "where": "^air silent", "original": "rx [0-9a-f]+; errors 0 in [0-9]+ out", "ported": "rx [0-9a-f]+"},
    {"name": "decrypted frame", "why": "The original clears the protected bit when the chip has decrypted a frame.", "key": "told",
     "where": "^receiving", "original": "rx .* decrypted", "ported": "rx 0842.*"},
]

# ---- mistakes that the comparison has to find -------------------------------------------------

SHARED_CODE = []
ACCESSORS = r"run_(read|write|read_region_1|write_region_1|write_2|set_region_4|bbp_read|bbp_write|rt3070_rf_\w+)"
RADIO, QUEUES, STATION, FILTER, FRAMES = (f"udi_rt3070usb/{f}" for f in
                                          ("radio.c", "queues.h", "station.h", "filter.h", "frames.h"))
MUTANTS = [
    ("wrong value at the start", STATION, "{0x1344, 0x92b20}", "{0x1344, 0x92b00}"),
    ("missing value at the start", STATION, "{0x1380, 0x2400ca}, ", ""),
    ("wrong receive filter", STATION, "queue_reg(b, 0x1400, 0x17f97);\n	queue_reg(b, 0x1004, 4);",
     "queue_reg(b, 0x1400, 0x17f93);\n	queue_reg(b, 0x1004, 4);"),
    ("transmitter left off", STATION, "queue_reg(b, 0x1004, 12);", "queue_reg(b, 0x1004, 8);"),
    ("BSSID in the wrong order", STATION, "addr[4] + addr[5]*256u", "addr[5] + addr[4]*256u"),
    ("slot times swapped", STATION, "(flags & 1) ? 0x209 : 0x214", "(flags & 1) ? 0x214 : 0x209"),
    ("bit 1 of 1404 lost", STATION, "(flags & 2) ? 0x13 : 3", "(flags & 2) ? 0x11 : 1"),
    ("queue with the values of video", STATION, "{0x214, 0x2373}", "{0x214, 0x2273}"),
    ("power of the next channel", STATION, "b->eeprom[82 + (val-2412)/5]", "b->eeprom[83 + (val-2412)/5]"),
    ("wrong frequency", FILTER, "case 1: return b->freq % 10;", "case 1: return b->freq % 10 + 1;"),
    ("wrong frequency offset", FILTER, "case 4: return b->eeprom[58];", "case 4: return b->eeprom[58] ^ 1;"),
    ("wrong mixer gain", FILTER, "v = (v & ~7u) | (b->eeprom[72] & 7);", "v = (v & ~7u) | (b->eeprom[72] & 3);"),
    ("wrong rate", FRAMES, "p[6] = i < 4 ? i : i - 4;", "p[6] = i < 4 ? i : i - 3;"),
    ("no answer asked for", FRAMES, "p[8] = !!ack;", "p[8] = ack && 0;"),
    ("wrong length", FRAMES, "p[10] = n & 255;", "p[10] = (n + 4) & 255;"),
    ("bad checksum passed on", FRAMES, "(p[body+5] & 0x8f)", "(p[body+5] & 0x8e)"),
    ("padding left in", FRAMES, "			p[20+i] = p[22+i];", "			p[20+i] = p[20+i];"),
    ("number of a frame out of range", QUEUES, "r->number % 15 + 1", "r->number % 16 + 1"),
    ("time limit", RADIO, "#define USB_LIMIT 5000", "#define USB_LIMIT 1000"),
    # What shows only after some time or after a failure.
    ("receiver stops after 300 frames", QUEUES, "		if (n) ++r->heard;", "		if (n && ++r->heard == 300) r->halted = 1;"),
    ("sender stops after 200 frames", QUEUES, "	++r->sent;", "	if (++r->sent == 200) r->halted = 2;"),
    ("receiver stops at a bad frame", QUEUES, "	if (!n || r->gone || r->closing || r->switching) {\n		resume_io(r);",
     "	if (!n || r->gone || r->closing || r->switching) {\n		if (n || r->switching || r->closing || r->aborting) resume_io(r);"),
    ("a failed bulk IN is the end", QUEUES, "#define BAD_IN 32", "#define BAD_IN 0"),
    ("a failed bulk OUT is the end", QUEUES, "#define BAD_OUT 8", "#define BAD_OUT 0"),
    ("a stall is not cleared", QUEUES, "	heal(r);\n}\n#endif", "	if (x->result == UDI_USB_STALL) r->halted = 0;\n	heal(r);\n}\n#endif"),
    ("a timeout is not cleared", QUEUES, "	heal(r);\n}\n#endif", "	if (x->result == UDI_USB_TIMEOUT) r->halted = 0;\n	heal(r);\n}\n#endif"),
    ("going on after a part of a frame", QUEUES, "x->length > 512 &&", "x->length > 65535 &&"),
    ("an old report for a new frame", QUEUES, "		r->stale = 1;", "		r->stale = 0;"),
    ("acknowledged and failed swapped", QUEUES, "v & 32 ? UDI_X_WLAN_TXS_ACKED : UDI_X_WLAN_TXS_FAILED",
     "v & 32 ? UDI_X_WLAN_TXS_FAILED : UDI_X_WLAN_TXS_ACKED"),
    ("repeats not reported", QUEUES, "t->retries = mcs != r->output[6] || phy", "t->retries = mcs != r->output[6] && phy"),
    ("failures of receiving never forgotten", QUEUES, "		r->bad_in = 0;\n		n = unpack", "		n = unpack"),
    ("failures of sending never forgotten", RADIO, "			r->bad_out = 0;\n", "			r->bad_out += 0;\n"),
    ("rate of a received frame", FRAMES, "legacy_rates[phy ? mcs+4 : mcs & 3]", "legacy_rates[phy ? mcs+3 : mcs & 3]"),
    ("frequency of a received frame", QUEUES, "cb->freq = r->b->freq;", "cb->freq = 2412;"),
    ("amplifier on while down", STATION, "		queue_reg(b, 0x1328, LISTEN_PINS);\n		b->stats",
     "		queue_reg(b, 0x1328, LISTEN_PINS | !op << 1);\n		b->stats"),
    ("key tables not cleared", STATION, "	if (at == 4112) {", "	if (at >= 3072) {"),
    ("no end of a frame of whole packets", FRAMES, "((8+body) % 512 ? 0 : 4)", "0"),
    ("the wrong endpoint is cleared", QUEUES, "r->pipe->ep_addr = r->halted & 1 ? r->in : r->out;",
     "r->pipe->ep_addr = r->halted & 1 ? r->out : r->in;"),
    ("nothing is sent after a stall", QUEUES, "		r->halted &= ~r->healing;\n", "		r->halted &= ~(r->healing & 1);\n"),
    ("a failed report is the end", RADIO, "else if (!ok && !lost(x, st)) {", "else if (!ok && 0 && !lost(x, st)) {"),
]
NOT_PORTED = {
    **dict.fromkeys(["run_rt3593_get_txpower", "run_rt3572_set_chan", "run_rt3593_set_chan", "run_rt5390_set_chan",
                     "run_rt5592_set_chan", "run_iq_calib", "run_rt5390_bbp_init", "run_rt3593_rf_init", "run_rt5390_rf_init",
                     "run_rt3593_rf_setup", "run_rt5390_rf_setup", "run_adjust_freq_offset", "run_rt2870_set_chan",
                     "run_rt2870_rf_write"], "other chips"),
    **dict.fromkeys(["run_efuse_read", "run_eeprom_read_2"], "adapters with another kind of ROM"),
    **dict.fromkeys(["run_updateedca", "run_updateedca_cb"], "WMM, which neither driver offers"),
    **dict.fromkeys(["run_delete_key", "run_delete_key_cb"], "keys in hardware"),
    **dict.fromkeys(["run_media_change"], "ifconfig"),
}
