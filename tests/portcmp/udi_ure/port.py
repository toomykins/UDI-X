# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""Realtek RTL8152/8153/8153B from OpenBSD's if_ure.c. host/portcmp/README.md explains the names."""
import struct
from pathlib import Path

NAME = "udi_ure"
BUS, CLASS, DECODE = "usb", "nic", "registers.c"
DIRECTORY = Path(__file__).resolve().parent
ORIGINAL = {
    "directory": "openbsd-4c5aa40da527",
    "address": "https://raw.githubusercontent.com/openbsd/src/4c5aa40da527/",
    "compile": ["sys/dev/usb/if_ure.c", "sys/net/if_media.c", *(f"sys/dev/mii/{n}.c" for n in
                ("mii", "mii_physubr", "ukphy", "ukphy_subr", "rgephy", "rlphy"))],
    "files": {
        "sys/dev/usb/if_ure.c":
            "e250742be2465f812709d7022632c7480b13d7952925833ff05927aae7f6c79d",
        "sys/dev/usb/if_urereg.h":
            "b266d10816545e5f4025aa764dba3b193c1e92552e6602eb1301695f3bd2fef1",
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
        "sys/dev/mii/mii.c":
            "b61a31f0bc697ee1af8f8dd6e491de6366a2800d366db9aa43ce2230ebba8fd0",
        "sys/dev/mii/mii.h":
            "0eaae895e30b0c45ae5cb216eeb1513b6e577bf38ebf260af16decfb3569e99f",
        "sys/dev/mii/mii_physubr.c":
            "38f8bc6ab3f0693371536d53f3dcc9761ca06ee22d0591423836b9bd4b488aa4",
        "sys/dev/mii/miidevs":
            "ddc06ed07bd23e454ca58707cc6ab006633232b090101d5cae57baa7b15fda90",
        "sys/dev/mii/miivar.h":
            "c5c43f761e2c7c84ae87c1b80135dfa360e0c44900afc69e4d89250fcec132b2",
        "sys/dev/mii/rgephy.c":
            "2526d220f3728585ffe63a978f6b3ad2c41a5dbf46f271c0cbaf71f9ba9f6120",
        "sys/dev/mii/rgephyreg.h":
            "7b5b56c425719ae6f3721d136c4d093741d363d9217359e54fbc23d73d9c1697",
        "sys/dev/mii/rlphy.c":
            "73b6bf966f4ce7b504e19ccc661647ca5242a89f9169de86be77c20c64a6f52d",
        "sys/dev/mii/ukphy.c":
            "a6b4759902ea7c063f2dc1a2e6a0e847676d79463e7e0c63f3c87e3bee2eb554",
        "sys/dev/mii/ukphy_subr.c":
            "e5bd2d11b53503fc06b8732b04415efe277bb9d355d789fffc1aeb3560992510",
        "sys/dev/ic/rtl81x9reg.h":
            "a3191a36010626ce26befa1faedc622d6d42b4fc3cc051b4fa03796c1b8c9f61",
        "sys/net/if_media.c":
            "59ff064132bbfa8b843954827f21d27e394780e6c2f0a9f9e771833b7a2186bf",
        "sys/net/if_media.h":
            "b9ac532c1cd615e375bc306059552c920dbda3ed4f8602e8345ccdae12078dcc",
        "sys/sys/queue.h":
            "a2abb97bd570e63c6f547174d2557d5d8c640bd669c61efdfd20d707e7a8dd13",
    },
}
CONSTANTS = [("sys/dev/usb/if_urereg.h", "urereg.h")]
DEVICE_TABLE = "sys/dev/usb/if_ure.c"

# ---- the device ------------------------------------------------------------------

CHIPS = ["4c00", "4c10", "5c00", "5c10", "5c20", "5c30", "6000", "6010"]
REFUSED = ["1030", "2020", "7020", "7030", "7410", "7420", "0000", "7cf0"]	# RTL8156 and later, and unknown ones
LOW, FULL, HIGH, SUPER = range(4)


def speeds(chip):
    return [FULL, HIGH] if chip < "5" else [HIGH, SUPER, FULL]


def link_speeds(chip):
    return [100, 10] if chip < "5" else [1000, 100, 10]


def usb_ids(chip):
    return 0x0BDA, 0x8152 if chip < "5" else 0x8153


def endpoints(speed):
    size = {FULL: 64, HIGH: 512, SUPER: 1024}[speed]
    return [(0x81, 2, size, 0), (0x02, 2, size, 0), (0x83, 3, 2, 8)]


def device(chip, **late):
    """The registers that answer a driver. late: milliseconds, or None for never."""
    def field(name, default):
        return late.get(name, default)

    lines = [
        f"fix PLA e612 2 7cf0 {chip}",				# TCR1: the version
        "set PLA e813 1 10 0",					# CR: the reset ends by itself
        "set PLA e84f 1 02 02",					# OOB_CTRL: LINK_LIST_READY
        "set PLA e000 2 0100 0100",				# ALDPS is off
        "set PLA e004 2 0002 0002",				# BOOT_CTRL: AUTOLOAD_DONE
        "set PHY a420 2 0007 0003",				# PHY_STATUS: LAN_ON
        "on PHY a400 2 8000 8000 0.3 PHY a400 2 ffff 1000",	# BMCR: the reset ends
        "on PHY a400 2 8000 8000 0.3 PHY a408 2 ffff 01e1",	# and ANAR has its default
        "set PHY a400 2 ffff 1000",
        # What mii(4) has to find for the PHY driver of each family. No measured
        # values: an RTL8201F and an RTL8211 as in OpenBSD's miidevs.
        "fix PHY a404 2 ffff 001c",
        f"fix PHY a406 2 ffff {'c816' if chip < '5' else 'c914'}",
        "fix PHY a40a 2 ffff 45e1",				# ANLPAR
        *link(chip, 0, False),
    ]
    if field("reset", 0.2) is not None:
        lines.append(f"on PLA e813 1 10 10 {field('reset', 0.2)} PLA e813 1 10 00")
    for name, there, gone in (("autoload", "PLA e004 2 0002 0002", "PLA e004 2 0002 0000"),
                              ("phy", "PHY a420 2 0007 0003", f"PHY a420 2 0007 {field('phy before', 1):04x}")):
        if name in late:
            lines.append(f"set {gone}")
            if late[name] is not None:
                lines.append(f"after {late[name]} {there}")
    if "list" in late:		# not ready after RE_INIT_LL, for so long
        lines.append("on PLA e8de 2 8000 8000 0 PLA e84f 1 02 00")
        if late["list"] is not None:
            lines.append(f"on PLA e8de 2 8000 8000 {late['list']} PLA e84f 1 02 02")
    if "aldps" in late:
        lines.append("set PLA e000 2 0100 0000")
        if late["aldps"] is not None:
            lines.append(f"on PHY a430 2 0004 0000 {late['aldps']} PLA e000 2 0100 0100")
    return lines


def link(chip, speed, full):
    """The partner, in the MAC's PHYSTATUS and in the PHY's registers."""
    status = {0: 0, 10: 0x06, 100: 0x0A, 1000: 0x12}[speed] | (1 if speed and full else 0)
    partner = {0: 0, 10: 0x0060 if full else 0x0020, 100: 0x01E0 if full else 0x00A0, 1000: 0x01E0}[speed]
    return [f"set PLA e908 2 541f {status:04x}", f"set PHY a402 2 ffff {0x796D if speed else 0x7949:04x}",
            f"set PHY a40a 2 03e0 {partner:04x}"]


def received(frames, rng, bits=0, runt=None, short=0, padded=True, extra=0):
    """One bulk IN transfer. bits: set in the first word of the first descriptor. runt: the length
    of the first frame. short, padded, extra: how the transfer ends."""
    data = b""
    for number, body in enumerate(frames):
        if number == 0 and runt is not None:
            body = body[:runt]
        # The other bits say what the chip saw in the frame. Neither driver needs them.
        words = [rng.getrandbits(32) for _ in range(6)]
        words[0] = words[0] & 0xFFFF0000 | len(body) + 4 | (0 if number else bits)
        words[1] &= ~0x10000		# no VLAN tag: the port does not have the chip take them out
        data += b"\0" * (-len(data) % 8)
        data += struct.pack("<6I", *words) + body + b"\xfc\xfc\xfc\xfc"
    if padded:
        data += b"\0" * (-len(data) % 8)
    return data[:len(data) - short] + rng.randbytes(extra)


def interrupt(chip, link):
    """What the interrupt endpoint says."""
    return "0400" if link else "0000"


# Accesses that fail, by the operation in which they do.
FAILURES = {
    "attach": ["PLA e612 r", "PLA e004 r", "PHY a420 r", "USB d432 w", "PLA c000 r", "PLA d000 r"],
    "up": ["PLA e813 w", "PLA c010 r", "PLA e84f r", "PLA c016 w", "PLA cd00 w", "PLA c000 w"],
    "promisc 1": ["PLA c010 w"],
    "multicast 01005e000001": ["PLA cd00 w"],
    "run 1200": ["PLA e908 r"],
    "down": ["PLA e813 w", "PLA e810 r"],
}

def one_by_one(match):
    """A transfer of several frames as one transfer for each. A single frame stays what it was."""
    data, at, lines = bytes.fromhex(match[1]), 0, []
    while at + 8 <= len(data):
        size = 8 + (struct.unpack_from("<I", data, at)[0] & 0x3FFFF)
        lines.append(f"OUT 02 {data[at:at + size].hex()}\n")
        at += (size + 3) & ~3
    return "".join(lines) if len(lines) > 1 else match[0]


# ---- differences that are meant ------------------------------------------------------

PHY_READS = r"(?:R PHY a4(?:0\w|1\w|32)\.4\n)"	# MII registers 0-15 and 25
INTENDED = [
    {"name": "mii attach",
     "why": "mii(4) looks for a PHY and resets it. The port knows that there is one, and does not use mii(4).",
     "where": ": attach$",
     "original": rf"{PHY_READS}+W PHY a400\.2 8000\n{PHY_READS}+(?=W PLA e813)"},
    {"name": "PHY setup of the RTL8153",
     "why": "The port restarts the autonegotiation without the PHY resets of rgephy(4), and offers no 1000BASE-T half "
            "duplex. It offers asymmetric pause in the copper bit, as if_ure.c does for the RTL8156: rgephy(4) sets the "
            "bit of 1000BASE-X, which means something else here.",
     "original": rf"(?:{PHY_READS}|W PHY a400\.2 8000\n)*W PHY a408\.2 05e1\nW PHY a412\.2 0300\nW PHY a400\.2 1200\n",
     "ported": r"W PHY a408\.2 0de1\nW PHY a412\.2 0200\nW PHY a400\.2 1200\n"},
    {"name": "PHY setup of the RTL8152",
     "why": "rlphy(4) resets the PHY and leaves the autonegotiation alone that starts by itself. The port starts it.",
     "original": rf"W PHY a400\.2 8000\n{PHY_READS}+(?=.*\n|\Z)",
     "ported": r"W PHY a408\.2 01e1\nW PHY a400\.2 1200\n"},
    {"name": "link poll of mii(4)",
     "why": "mii(4) asks the PHY, the port only PHYSTATUS. What each makes of it is compared.",
     "original": rf"(?<!R PLA d398\.4\n)(?:{PHY_READS}|R PLA e908\.4\n)+"},
    {"name": "link poll of the port", "why": "see above",
     "ported": r"(?<!R PLA d398\.4\n)(?:R PLA e908\.4\n)+"},
    {"name": "receive buffer",
     "why": "The port's bulk IN transfers have 16 KiB and not 32 KiB, and RX_EARLY_SIZE follows from that.",
     "original": r"(W USB d42e\.2 |F USB d42c\.4 )(?:1e7b|0f3d)(\w*)\n",
     "ported": r"(W USB d42e\.2 |F USB d42c\.4 )(?:0e7b|073d)(\w*)\n", "to": r"\1early\2"},
    {"name": "filter order", "why": "The original reads RCR before it writes MAR, the port after it.",
     "original": r"R PLA c010\.4\n(W PLA cd00\.8 \w+\n)(?=W PLA c010\.4)", "to": r"\1R PLA c010.4\n"},
    {"name": "PHY registers",
     "why": "What the two ways to set up the PHY leave behind.",
     "original": r"F PHY a400\.2 1[02]00\n(?:F PHY a408\.2 05e1\nF PHY a412\.2 0300\n)?",
     "ported": r"F PHY a400\.2 1200\nF PHY a408\.2 0(?:1e1|de1\nF PHY a412\.2 0200)\n"},
    {"name": "transfers while down",
     "why": "The port leaves its bulk IN transfers posted while the interface is down, and drops what arrives.",
     "where": ": down$", "original": r"ABORT 81\n"},
    {"name": "interrupt endpoint", "why": "The original does not use it. The port hears of link changes from it.",
     "ported": r"ABORT 83\n"},
    {"name": "reset twice", "why": "The port resets the chip when its network client leaves and again when it is unbound.",
     "where": ": detach$", "ported": r"(W PLA e813\.1 10\nR PLA e810\.4\n)\1", "to": r"\1"},
    {"name": "watchdog of an idle interface",
     "why": "With its one transmit buffer in use the original marks the queue full. When it is sent, ifq_restart() sets the "
            "watchdog's timer again though nothing is left to send, and 5 s later that counts as an error.",
     "where": r": (?!tx )", "original": r"UP errors 0 in 1 out\n"},
    {"name": "watchdog after a frame", "why": "The same, where the script waits long enough after a frame.",
     "where": ": tx ", "original": r"UP errors 0 in 1 out\n(?=\Z)"},
    {"name": "old link state",
     "why": "The original does not tell the stack that the link is gone when the interface goes down, so for a second after "
            "the next start the old state is still there. The port starts with no link.",
     "where": "fail .*: up$", "original": r"UP link \d+ full\n(?=(?:.*\n)*UP link 0 down\n)"},
    {"name": "first look at the link", "why": "The original looks when mii(4) starts, the port at its first poll a second later.",
     "where": "linked at attach: attach$", "ported": r"UP link 0 down\n(?=UP link 1000 full\n)"},
    {"name": "order of the end", "why": "The port resets the chip before it ends the transfers, the original after.",
     "where": ": detach$",
     "ported": r"(W PLA e813\.1 10\nR PLA e810\.4\n)(ABORT 81\n)", "to": r"\2\1"},
    {"name": "transfers at an unplug",
     "why": "The original ends its transfer. Those of the port end by themselves, as does a link poll at that time.",
     "where": "unplug idle: unplug$", "original": r"ABORT 81\n", "ported": r"C on a device that is gone\n", "to": ""},
    {"name": "several transfers", "why": "The port has four bulk IN transfers posted, and ends them after a stall.",
     "where": "bulk (many )?stall: in ", "ported": r"ABORT 81\n(?=CLEAR_HALT 81\n)"},
    {"name": "error counter", "why": "The original prints failed bulk IN transfers and does not count them.",
     "where": "bulk (many )?(error|timeout): in ", "ported": r"UP errors 1 in 0 out\n"},
    {"name": "CRC errors", "why": "The original hands frames with the CRC error bit to the stack. The port counts them.",
     "where": "rx CRC error: in ", "original": r"UP rx \w{140}\n((?:UP rx \w+\n)*)",
     "ported": r"((?:UP rx \w+\n)*)UP errors 1 in 0 out\n", "to": r"\1<error>\n"},
    {"name": "runts", "why": "The original leaves it to ether_input() to drop what has no whole header. The port counts it.",
     "where": "rx runt: in ", "original": r"UP rx \w{16}\n((?:UP rx \w+\n)*)",
     "ported": r"((?:UP rx \w+\n)*)UP errors 1 in 0 out\n", "to": r"\1<error>\n"},
    {"name": "short transfers",
     "why": "An empty transfer, or less than a descriptor after the last frame, counts as an error in the original only.",
     "where": "rx (empty|not padded|bytes left over): in ", "original": r"UP errors 1 in 0 out\n"},
    {"name": "VLAN tags", "why": "udi_nic has no place for a VLAN tag, so the port leaves it in the frame: CPCR_RX_VLAN is off.",
     "original": r"([WF] PLA e854\.[24] \w*)([4-7c-f])(\w)\n",
     "to": lambda m: f"{m[1]}{int(m[2], 16) & ~4:x}{m[3]}\n"},
    {"name": "offloads", "why": "udi_nic drivers get and give whole frames. The original can have the chip do IPv4, TCP "
                                "and UDP checksums and VLAN tags.",
     "where": ": attach$", "original": r"UP offloads 27\n"},
    {"name": "several frames in a transfer",
     "why": "The original puts the frames that wait into one transfer of up to 16 KiB. The port sends one for each.",
     "where": ": tx ", "original": r"^OUT 02 (\w+)\n(?:OUT 02 \n)?", "to": one_by_one},
    {"name": "frames that wait for a link: port", "must": True,
     "why": "The port sends them when the link is there and the MAC set up, the original with the next frame.",
     "where": "no link: set PLA e908 2 541f (?!0000)",
     "ported": r"^(?:TIMEOUT 02 10000\n)?OUT 02 \w+\n(?!(?:.*\n)*W )"},
    {"name": "frames that wait for a link: original", "why": "see above", "where": "no link: tx ",
     "original": r"^(?:TIMEOUT 02 10000\n)?OUT 02 \w+\n(?=OUT 02)"},
    {"name": "more groups than the port keeps", "why": "From 33 on the port takes in all multicast frames.",
     "where": "many groups: multicast \\w", "original": r"W PLA cd00\.8 \w+\n", "ported": r"W PLA cd00\.8 f{16}\n"},
    {"name": "reset at the end", "why": "The port also resets a chip that is down already when it is unbound.",
     "where": "detach down: detach$", "ported": r"ABORT 81\nW PLA e813\.1 10\nR PLA e810\.4\n"},
    {"name": "data of the interrupt endpoint", "why": "Only the port uses it.",
     "where": "interrupt endpoint: (taken|in 83)", "original": r"(?:! nobody took IN data on 83\n)+",
     "ported": r"TIMEOUT 83 0\n|CLEAR_HALT 83\n", "to": ""},
    {"name": "failure of a link poll", "why": "The original does not read PHYSTATUS while an RTL8152 keeps its link.",
     "where": "fail run .*: taken", "original": r"! no access came to fail at e908\n"},
    {"name": "FC_PATCH_TASK of version 6010",
     "why": "The original tests URE_CHIP_VER_6010 but never sets it, so its code for this version does not run. The port "
            "does what it says.",
     "where": "^6010 ",
     "ported": r"R USB d4e8\.4\nW USB d4e8\.2 (\w{3})([014589cd])\nR USB d4e8\.4\nW USB d4e8\.2 \1[2367abef]\n"
               r"|F USB d4e8\.2 \w{3}[2367abef]\n"},
    {"name": "BMU reset", "why": "The port reads BMU_RESET again before it sets the bits.",
     "ported": r"(W USB d4b0\.1 \w+\n)R USB d4b0\.4\n", "to": r"\1"},
]

# ---- mistakes that the comparison has to find -------------------------------------------

URE, CORE, PROPS = "udi_ure/ure.c", "usbnet/usbnet_core.h", "udi_ure/udiprops.txt"
MUTANTS = [
    ("wrong constant in a table", URE, "URE_USB_CONNECT_TIMER, 0x0001", "URE_USB_CONNECT_TIMER, 0x0002"),
    ("wrong constant in the header", "udi_ure/urereg.h", "URE_LANWAKE_CLR_EN	0x01", "URE_LANWAKE_CLR_EN	0x02"),
    ("wrong device ID", "udi_ure/udiprops.txt", "usb_vendor_id ubit32 0x050d usb_product_id ubit32 0x047a",
     "usb_vendor_id ubit32 0x050d usb_product_id ubit32 0x074a"),
    ("missing write", URE, "	OP(O_W1, P, URE_PLA_MTPS, MTPS_JUMBO, 0, 0, 0),\n", ""),
    ("two writes swapped", URE, """	OP(O_CLR2, P, URE_PLA_FMC, URE_FMC_FCR_MCU_EN, 0, 0, 0),
	OP(O_SET2, P, URE_PLA_FMC, URE_FMC_FCR_MCU_EN, 0, 0, 0),
""", """	OP(O_SET2, P, URE_PLA_FMC, URE_FMC_FCR_MCU_EN, 0, 0, 0),
	OP(O_CLR2, P, URE_PLA_FMC, URE_FMC_FCR_MCU_EN, 0, 0, 0),
"""),
    ("two independent writes swapped", URE, """	OP(O_W2, P, URE_PLA_WDT6_CTRL, URE_WDT6_SET_MODE, 0, 0, 0), \\
	OP(O_W2, P, URE_PLA_REALWOW_TIMER, 0, 0, 0, 0), \\
""", """	OP(O_W2, P, URE_PLA_REALWOW_TIMER, 0, 0, 0, 0), \\
	OP(O_W2, P, URE_PLA_WDT6_CTRL, URE_WDT6_SET_MODE, 0, 0, 0), \\
"""),
    ("missing delay of 1 ms", URE, "	OP(O_SLEEP, 0, 0, 1, 0, 0, 0),	/* the first look is not at once */\n", ""),
    ("delay of 2 ms and not 20 ms", URE, "OP(O_SLEEP, 0, 0, 20, 0, 0, 0),\n	OP(O_CLR2, P, URE_PLA_LED_FEATURE",
     "OP(O_SLEEP, 0, 0, 2, 0, 0, 0),\n	OP(O_CLR2, P, URE_PLA_LED_FEATURE"),
    ("poll that gives up too early", URE, "#define URE_POLL_MS	1000", "#define URE_POLL_MS	50"),
    ("byte order of the transmit header", URE, "un_put_le32(h, (udi_ubit32_t)n | URE_TXPKT_TX_FS | URE_TXPKT_TX_LS);",
     "un_put_le32(h, swap32((udi_ubit32_t)n | URE_TXPKT_TX_FS | URE_TXPKT_TX_LS));"),
    ("byte order of the multicast hash", URE, "v = swap32(h[0]);\n				h[0] = swap32(h[1]);",
     "v = swap32(swap32(h[0]));\n				h[0] = h[1];"),
    ("read-modify-write that loses bits", URE, "OP(O_SET1, P, URE_PLA_CONFIG6,", "OP(O_W1, P, URE_PLA_CONFIG6,"),
    ("mask that keeps old bits", URE, "OP(O_RMW2, U, URE_USB_SSPHYLINK2, URE_PWD_DN_SCALE_MASK,",
     "OP(O_RMW2, U, URE_USB_SSPHYLINK2, 0,"),
    ("wrong chip version", URE, "URE_USB2PHY_L1 | URE_USB2PHY_SUSPEND,\n	   0, W_5C10, 0)",
     "URE_USB2PHY_L1 | URE_USB2PHY_SUSPEND,\n	   0, W_5C10 | W_5C20, 0)"),
    ("wrong condition on the USB speed", URE, "URE_PLA_RXFIFO_CTRL2, URE_RXFIFO_THR3_FULL, 0, 0, C_FS)",
     "URE_PLA_RXFIFO_CTRL2, URE_RXFIFO_THR3_FULL, 0, 0, C_NFS)"),
    ("wrong register space", URE, "OP(O_W1, U, URE_USB_TX_AGG,", "OP(O_W1, P, URE_USB_TX_AGG,"),
    ("wrong width", URE, "OP(O_W2, P, URE_PLA_RXFIFO_CTRL1, URE_RXFIFO_THR2_NORMAL,",
     "OP(O_W4, P, URE_PLA_RXFIFO_CTRL1, URE_RXFIFO_THR2_NORMAL,"),
    ("timeout that is no error", URE, "			un_seq_end(rd, UDI_STAT_HW_PROBLEM);\n			return 0;\n		}\n		if (o->addr == 0xe000)",
     "			return 1;\n		}\n		if (o->addr == 0xe000)"),
    ("stall without CLEAR_HALT", CORE, "	rd->ep_flags[ep] |= UN_EPF_HALT;\n", "	(void)ep;\n"),
    ("failed transmission not counted", CORE, "		rd->tx_errors++;\n		un_xfer_log(rd, \"bulk OUT\", r);",
     "		un_xfer_log(rd, \"bulk OUT\", r);"),
    ("no empty packet after a full one", URE, "rd->tx_zlp = TRUE;", "rd->tx_zlp = FALSE;"),
    ("CRC left on a received frame", URE, "len - ETHER_CRC_LEN,\n				    0)", "len,\n				    0)"),
    ("wrong alignment of received frames", URE, "o = (o + URE_RX_BUF_ALIGN - 1) & ~(udi_size_t)(URE_RX_BUF_ALIGN -",
     "o = (o + 3) & ~(udi_size_t)(4 -"),
    ("MAC not set up again at a new speed", URE, "if (st != 0 && st != c->link) {", "if (st != 0 && c->link == 0) {"),
    ("link speed from the wrong bit", URE, "(st & URE_PHYSTATUS_100MBPS) ? 100 : 10", "(st & URE_PHYSTATUS_10MBPS) ? 100 : 10"),
    ("chip not stopped when the interface goes down", URE,
     "			ure_start_tabs(rd, ure_stop_ops, NULL, NULL, NULL);\n", "			un_seq_end(rd, UDI_OK);\n"),
    # The first version of this comparison did not see these.
    ("delay of 70 ms and not 20 ms", URE, "OP(O_SLEEP, 0, 0, 20, 0, 0, 0),\n	OP(O_CLR2, P, URE_PLA_LED_FEATURE",
     "OP(O_SLEEP, 0, 0, 70, 0, 0, 0),\n	OP(O_CLR2, P, URE_PLA_LED_FEATURE"),
    ("window of the PHY not set before the last ALDPS write", URE,
     "	case O_OCPRMW:		/* read, clear a, set b, write */\n"
     "		if (s == 0) {",
     "	case O_OCPRMW:		/* read, clear a, set b, write */\n"
     "		if (s == 0 && o->b != 0)\n"
     "			s = c->sub++;\n"
     "		if (s == 0) {"),
    ("multicast list forgotten at the next start", URE,
     "			rd->s_pc = 1;\n"
     "			c->link = 0;\n"
     "			ure_start_tabs(rd, ure_stop_ops, (c->w & W_8152) ?",
     "			rd->s_pc = 1;\n"
     "			c->link = 0;\n"
     "			rd->n_mc = 0;\n"
     "			ure_start_tabs(rd, ure_stop_ops, (c->w & W_8152) ?"),
    ("filter request ignored while down", CORE,
     "	case UDI_NIC_PROMISC_ON:	rd->promisc = TRUE; break;",
     "	case UDI_NIC_PROMISC_ON:	rd->promisc = rd->enabled; break;"),
    ("interrupt status is read wrongly and stops the endpoint", CORE,
     "			chip_intr(rd, d, n);\n"
     "		un_in_arm(rd);",
     "			chip_intr(rd, d, n);"),
    ("a flag of the receive descriptor taken for an error", URE,
     "if (w & URE_RD_CRC)",
     "if (w & (URE_RD_CRC | 0x00010000UL))"),
    ("short frames are padded", URE,
     "	udi_ubit8_t *h = rd->txmem + UN_TXHDR - URE_TXPKT_SIZE;\n",
     "	udi_ubit8_t *h = rd->txmem + UN_TXHDR - URE_TXPKT_SIZE;\n"
     "\n"
     "	if (n < 60)\n"
     "		n = 60;"),
    ("short frames are dropped", CORE,
     "if (len < 14 || len > UN_TXSZ) {",
     "if (len < 60 || len > UN_TXSZ) {"),
    ("received transfers out of order", CORE,
     "	i = rd->rx_done[rd->rx_dh];\n"
     "	rd->rx_dh = (rd->rx_dh + 1) % UN_NRX;\n",
     "	i = rd->rx_done[(rd->rx_dh + rd->rx_dn - 1) % UN_NRX];\n"),
    ("frames are sent without a link", CORE,
     "if (!rd->link_up || rd->tx_halted || rd->tx_hold ||",
     "if (rd->tx_halted || rd->tx_hold ||"),
    ("transmit transfer never times out", CORE,
     "	x->timeout_ms = UN_TX_TIMEOUT;",
     "	x->timeout_ms = 0;"),
    ("control transfer times out after 1 ms", URE,
     "#define UN_CTL_TIMEOUT	5000",
     "#define UN_CTL_TIMEOUT	1"),
    ("every device of the vendor matches", PROPS,
     "message 111 ",
     "device 199 1 usb_vendor_id ubit32 0x0bda usb_intfc_class ubit32 255\n"
     "message 199 any\n"
     "message 111 "),
    ("wrong class in one device line", PROPS,
     "usb_product_id ubit32 0x9819 usb_intfc_class ubit32 255",
     "usb_product_id ubit32 0x9819 usb_intfc_class ubit32 2"),
    ("received packets not counted", CORE,
     "		rd->rx_packets++;\n",
     ""),
    ("PHY that is powered down is not accepted", URE,
     "v == URE_PHY_STAT_LAN_ON || v == URE_PHY_STAT_PWRDN ||",
     "v == URE_PHY_STAT_LAN_ON ||"),
    ("unknown chip driven as an RTL8153B", URE,
     "		case 0x6000: c->w = W_8153B; break;",
     "		case 0x7410: case 0x6000: c->w = W_8153B; break;"),
    ("an empty transfer is not posted again", CORE,
     "	un_xfer_free_buf(x);\n"
     "	rd->rx_cur = i;\n",
     "	un_xfer_free_buf(x);\n"
     "	if (n == 0)\n"
     "		return;\n"
     "	rd->rx_cur = i;\n"),
    ("receiver dead after 8 errors", CORE,
     "	rd->rx_err_run = 0;\n"
     "	un_rx_arm_all(rd);\n",
     "	rd->rx_err_run = 0;\n"),
    ("queued frames lost when several are sent at once", CORE,
     "		if (s < 0 || (rd->tx_zlp && s2 < 0))\n"
     "			return;",
     "		if (s < 0 || (rd->tx_zlp && s2 < 0)) {\n"
     "			if (rd->txq_head->chain)\n"
     "				rd->txq_head->chain = rd->txq_head->chain->chain;\n"
     "			return;\n"
     "		}"),
    ("half of a large transfer: buffer of 8 KiB", URE,
     "	rd->rx_len = UN_RXSZ;\n"
     "	rd->intr_len",
     "	rd->rx_len = 8192;\n"
     "	rd->intr_len"),
    ("frames sent before the MAC is set up", URE,
     "				rd->tx_hold = TRUE;\n",
     "				ure_link(rd, st);\n"),
    ("a runt ends the transfer", URE,
     "if (len <= ETHER_CRC_LEN || o",
     "if (len < ETHER_CRC_LEN + 14 || o"),
]
# Functions of the original that the port leaves out, with the reason.
NOT_PORTED = {
    **dict.fromkeys(["ure_aldps_en", "ure_rtl8157_eee_en", "ure_rtl8157_ocp_reg_read", "ure_rtl8157_ocp_reg_write",
                     "ure_ocp_cmd_read", "ure_ocp_cmd_write", "ure_rtl8157_init", "ure_rtl8157_phy_config",
                     "ure_rtl8159_phy_config", "ure_rxcsum_v2", "ure_wait_for_flash", "ure_link_state",
                     "ure_get_link_status"], "RTL8156 and later"),
    **dict.fromkeys(["ure_loadfirmware", "ure_fw_write", "ure_fw_chunk", "ure_phy_patch_request"],
                    "firmware, for RTL8156 and later"),
    **dict.fromkeys(["ure_ifmedia_sts", "ure_add_media_types"], "ifconfig's media list"),
}
TX_HEADER = 8
LATE = {
    "registers": {"autoload": 90, "phy": 130, "reset": 40, "list": 30, "aldps": 7},
    "no autoload": {"autoload": None},
    "no phy": {"phy": None},
    "phy off": {"phy": 130, "phy before": 5},	# one of the states that end the first wait
    "phy external": {"phy": 130, "phy before": 2},
    "no list": {"list": None},
    "no aldps": {"aldps": None},
    "no reset": {"reset": None},
}
STAYS_DOWN = ["no autoload", "no list"]
# Transfers other than whole frames, each padded to 8 bytes. See received().
RX_ODD = [
    {"name": "CRC error", "sizes": (70, 80), "bits": 0x8000},
    {"name": "cut", "short": 8},
    {"name": "cut in the first", "short": 80},
    {"name": "empty", "sizes": ()},
    {"name": "not padded", "sizes": (60, 61), "padded": False},
    {"name": "bytes left over", "extra": 8},
    {"name": "no contents", "runt": 0},
    {"name": "runt", "runt": 8},
    {"name": "full", "sizes": (*[1514] * 10, 916)},		# 16 KiB
]


def applies(late, chip):
    """An RTL8152 has no such steps."""
    return chip >= "5" or late not in ("no autoload", "no phy", "phy off", "phy external", "no aldps")


SHARED_CODE = ["usbnet"]
ACCESSORS = r"ure_(ctl|(read|write)_\w+|ocp_reg_\w+|phy_read|phy_write|miibus_(read|write)reg)"
CONSTANTS_LEFT_OUT = set()
# RTL8156 and later need other code.
IDS_LEFT_OUT = {"ASUS_RTL8156", "ELECOM_RTL8156B", "REALTEK_RTL8156", "REALTEK_RTL8157", "REALTEK_RTL8159",
                "TRENDNET_RTL8156"}
