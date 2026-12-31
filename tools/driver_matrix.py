#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""Render DRIVERS.md from the default manifests and reviewed test coverage."""
import argparse
import re
from pathlib import Path

from gen_sprops import logical_lines

ROOT = Path(__file__).resolve().parents[1]
GROUPS = {
    "Storage": "ahci ata blkpart nvme ramdisk sd sdhci sdmmc sunxi_mmc vioblk vioscsi",
    "Networking and radio": "atl1e cdce em rt2800 rtl8168 smsc sun8i_emac ubt ure vionet",
    "USB bus and peripherals": "dwc2 ehci ohci uhci uhid umass usbd uvc xhci",
    "Display, sound and input": "bcm2835_fb bochs_display gma950 hda i8042 viogpu vioinput",
    "Platform, serial and time": (
        "bcm2835_rng bcm2835_wdt ec pl011 resnull rtc sun8i_ccu sunxi_rtc sunxi_wdt "
        "uart16550 viorng vioserial"
    ),
    "AC100 development packages": (
        "f3307 nvec ramoops rt3070usb tegra_dc tegra_i2c tegra_pwm tegra_rtc"
    ),
}

# A component test exercises a part of a driver, not a UDI binding.
COVERAGE = {
    **dict.fromkeys(("ahci", "blkpart", "bochs_display", "cdce", "ehci", "em", "hda", "nvme",
                     "ohci", "sd", "sdhci", "sdmmc", "uart16550", "uhci", "uhid", "umass",
                     "usbd", "vioblk", "viogpu", "vioinput", "vionet", "viorng", "vioscsi",
                     "vioserial", "xhci"), "QEMU × 3"),
    **dict.fromkeys(("ata", "i8042", "rtc"), "QEMU x86-64"),
    "ramdisk": "Guest fixture",
    "rtl8168": "Linux mock",
    **dict.fromkeys(("f3307", "ramoops", "tegra_i2c", "tegra_pwm", "tegra_rtc"), "UDI fixture"),
    "rt3070usb": "Component only (frame codec)",
    "tegra_dc": "Component only (scanout)",
    "nvec": "Component only (core and adapter)",
}

# One recorded exercise per package. A model can stand in for one peripheral
# even when the underlying controller runs in QEMU.
HISTORY = {
    "ahci": "QEMU SATA disk I/O",
    "ata": "Model ATA and ATAPI reads",
    "blkpart": "QEMU USB disk partitions",
    "nvme": "QEMU two namespaces and read-only I/O",
    "ramdisk": "Model block I/O round trips",
    "sd": "QEMU USB disk reads and flushes",
    "sdhci": "QEMU PCI SDSC and SDHC",
    "sdmmc": "QEMU SD I/O and removal",
    "sunxi_mmc": "QEMU Orange Pi SDHC",
    "vioblk": "QEMU disk I/O and flushes",
    "atl1e": "Model frame exchange",
    "cdce": "Model NCM and ECM traffic",
    "em": "QEMU ARP and ICMP",
    "rt2800": "Model TX/RX without radio",
    "rtl8168": "Model frames and interrupts",
    "smsc": "Model LAN9512 on xHCI. One EHCI unbind failed.",
    "sun8i_emac": "QEMU Orange Pi interrupts",
    "ubt": "Model Bluetooth HCI and ACL echo",
    "ure": "Model RTL8152 and RTL8153",
    "vionet": "QEMU ARP and ICMP",
    "dwc2": "QEMU Raspberry Pi USB",
    "ehci": "QEMU Orange Pi disk and keyboard",
    "ohci": "QEMU Orange Pi interrupts and polling",
    "uhci": "Model hub and replug",
    "uhid": "Model keyboard and mouse",
    "umass": "QEMU USB disk I/O",
    "usbd": "Model hub enumeration and detach",
    "uvc": "Model YUYV, MJPG and unplug",
    "xhci": "QEMU xHCI and NEC xHCI",
    "bcm2835_fb": "QEMU Raspberry Pi framebuffer",
    "bochs_display": "QEMU display modes",
    "gma950": "Model display modes",
    "hda": "QEMU ICH6 duplex and ICH9 output",
    "i8042": "Model PS/2 input",
    "vioinput": "QEMU keyboard, mouse and tablet",
    "bcm2835_rng": "QEMU Raspberry Pi entropy reads",
    "bcm2835_wdt": "QEMU Raspberry Pi watchdog",
    "ec": "Model ownership and timeouts",
    "pl011": "QEMU Arm virt live unbind",
    "resnull": "QEMU Orange Pi with resources already enabled",
    "rtc": "Model CMOS time and alarm",
    "sun8i_ccu": "QEMU Orange Pi clocks and resets",
    "sunxi_rtc": "QEMU H3 clock reads",
    "sunxi_wdt": "QEMU H3 watchdog reset",
    "uart16550": "Model UART I/O",
    "viorng": "QEMU entropy reads",
    "f3307": "Model ACM and WDM transfers",
    "nvec": "Model keyboard, touch and power",
    "ramoops": "Model ring ordering and bounds",
    "rt3070usb": "Model association and Ethernet echo",
    "tegra_dc": "Model scanout binding and mapping refusal",
    "tegra_i2c": "Model codec ID and DVC sensor faults",
    "tegra_pwm": "Model duty readback and restore",
    "tegra_rtc": "Model latch order and invalid samples",
}

HARDWARE = {
    "ata": "901 SSD reads",
    "sdhci": "AC100 1-bit and 8-bit eMMC reads",
    "sdmmc": "AC100 1-bit and 8-bit eMMC reads",
    "atl1e": "901 bring-up",
    "rtl8168": "RTL8168H MAC loopback",
    "ubt": "AC100 HCI commands and two discovery runs",
    "ehci": "901 BIOS handoff and AC100 hub, camera and mouse transfers",
    "uhci": "901 USB storage path",
    "uhid": "AC100 mouse wheel in both directions",
    "umass": "901 USB stick and card reader reads",
    "usbd": "901 USB storage and AC100 hub and device enumeration",
    "uvc": "AC100 [Tegra profile](drivers/udi_uvc/tegra.txt), seven modes listed and 160×120 capture",
    "gma950": "901 internal display",
    "i8042": "901 keyboard",
    "ec": "901 temperature and hotkey queries",
    "nvec": "AC100 keyboard",
    "rt3070usb": "AC100 station profile, WPA2, DHCP and ping. **Link lost after 1–2 min**",
    "tegra_dc": "AC100 inherited LCD scanout",
    "tegra_i2c": "AC100 ALC5632 codec ID via [normal I²C](drivers/udi_tegra_i2c/normal.txt)",
    "tegra_rtc": "AC100 clock read",
}

# From the most to the least extensive public check.
SUITES = ("QEMU × 3", "QEMU × 2", "QEMU x86-64", "QEMU RV64", "QEMU AArch64", "QEMU qtest",
          "Guest fixture", "Linux mock", "UDI fixture", "Component only")
ARCHS = {"x86_64": "x86-64", "rv64": "RV64", "arm64": "AArch64"}
# Drivers from elsewhere. They keep their names and places, and the tables of
# UDI-X packages leave them out. Drop-in groups can test them.
ELSEWHERE = {"shrkudi": "udiref-2001-09-30/driver/shrkudi/udiprops.txt",
             "ne2000": "third_party/acess2/UDI/drivers/net_ne2000/udiprops.txt"}
DROP_INS = {}
QTESTS = {}


def read_coverage(path, where_key):
    """Add a drop-in test: a minikernel group, which names its archs
    (host/minikernel/groups/README.md), or a qtest test, which names its
    boards (host/qtest/README.md)."""
    name = path.parent.name
    head, package = {}, None
    packages = {}
    head_keys = ("boards",)
    if where_key == "archs":
        head_keys = ("archs", "variants", "targets", *(f"variants-{arch}" for arch in ARCHS))
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        key, _, value = line.partition("#")[0].strip().partition(" ")
        value = " ".join(value.split())
        if not key:
            continue
        where = f"{path.relative_to(ROOT)}:{number}"
        if not value or not (key in head_keys if package is None
                             else key in ("category", "suite", "history")) and key != "package":
            raise SystemExit(f"{where}: unexpected {line.strip()!r}")
        if key == "package":
            package = packages.setdefault(value.removeprefix("udi_"), {})
        else:
            (head if package is None else package)[key] = value
    archs = head.get(where_key, "").split()
    if (not archs or where_key == "archs" and not set(archs) <= ARCHS.keys() or
            len(set(archs)) != len(archs) or
            not re.fullmatch(r"[a-z0-9][a-z0-9-]*", name)):
        raise SystemExit(f"{path}: want a lower-case name and {where_key}")
    if where_key == "boards" and not packages:
        raise SystemExit(f"{path}: want at least one package")
    if not (path.parent / "README.md").is_file():
        raise SystemExit(f"{path.parent} has no README.md")
    if where_key == "boards":
        label = "QEMU qtest"
    else:
        label = f"QEMU × {len(archs)}" if len(archs) > 1 else f"QEMU {ARCHS[archs[0]]}"
    for key, fields in packages.items():
        if key in ELSEWHERE:
            if fields:
                raise SystemExit(f"{path}: {key} is not in the tables and takes no other keys")
            continue
        suite = fields.get("suite", label)
        if suite not in SUITES:
            raise SystemExit(f"{path}: unknown suite {suite!r}")
        if suite.startswith("QEMU") and suite != label:
            raise SystemExit(f"{path}: udi_{key} is {label}, not {suite}")
        COVERAGE[key] = min(COVERAGE.get(key, suite), suite,
                            key=lambda s: SUITES.index(s.partition(" (")[0]))
        if "history" in fields:
            HISTORY.setdefault(key, fields["history"])
        listed = [title for title, keys in GROUPS.items() if key in keys.split()]
        if "category" in fields and listed not in ([], [fields["category"]]):
            raise SystemExit(f"{path}: udi_{key} is listed under {listed[0]}")
        if not listed:
            if fields.get("category") not in GROUPS:
                raise SystemExit(f"{path}: udi_{key} needs a category: {', '.join(GROUPS)}")
            GROUPS[fields["category"]] = " ".join(
                sorted([key, *GROUPS[fields["category"]].split()]))
    (DROP_INS if where_key == "archs" else QTESTS)[name] = (archs, sorted(packages))


def names(keys):
    return ", ".join(f"[`{key}`]({ELSEWHERE[key]})" if key in ELSEWHERE else f"`udi_{key}`"
                     for key in keys)


def row(key):
    path = Path("drivers") / ("udi_" + key) / "udiprops.txt"
    props = (ROOT / path).read_text(encoding="ascii")
    lines = [words for _, words in logical_lines(props, str(path))]
    messages = {t[1]: " ".join(t[2:]) for t in lines if t[0] == "message"}
    title = messages[next(t[1] for t in lines if t[0] == "name")]
    ext = [t[1] for t in lines if t[0] == "requires" and
           (t[1].startswith("udi_x_") or t[1] in ("udi_usbhc", "udi_usbdi"))]
    sources = [name for t in lines if t[0] == "source_files" for name in t[1:]]
    if not any(name.endswith(".c") for name in sources):
        raise SystemExit(f"No C sources in {path}")
    for source in sources:
        if not (ROOT / path.parent / source).is_file():
            raise SystemExit(f"{path} lists missing source {source}")
    label = f"[`udi_{key}`]({path})"
    notes = path.parent / "PROVENANCE.md"
    if (ROOT / notes).is_file():
        label += f" · [notes]({notes})"
    return " | ".join([f"{label}<br>{title}", f'**{COVERAGE.get(key, "Compile only")}**',
                       HISTORY.get(key, "—"), HARDWARE.get(key, "—"),
                       ", ".join(f"`{x}`" for x in ext) or "—"])


def render():
    for path in sorted((ROOT / "host/minikernel/groups").glob("*/coverage")):
        read_coverage(path, "archs")
    for path in sorted((ROOT / "tests/qtest").glob("*/test.conf")):
        if not path.with_name("coverage").is_file():
            raise SystemExit(f"{path.parent} has no coverage file")
        read_coverage(path.with_name("coverage"), "boards")
    manifests = list((ROOT / "drivers").glob("*/udiprops.txt"))
    actual = {f.parent.name for f in manifests}
    expected = ["udi_" + k for keys in GROUPS.values() for k in keys.split()]
    if set(expected) != actual or len(expected) != len(actual):
        raise SystemExit(f"Review driver groups in {__file__}: {sorted(actual ^ set(expected))}")
    if not (COVERAGE.keys() | HISTORY.keys() | HARDWARE.keys()) <= {name[4:] for name in actual}:
        raise SystemExit("Coverage references an unknown package")
    qemu = list(COVERAGE.values()).count("QEMU × 3")
    x86 = list(COVERAGE.values()).count("QEMU x86-64")
    qtest = list(COVERAGE.values()).count("QEMU qtest")
    other = sum(label.startswith("QEMU") for label in COVERAGE.values()) - qemu - x86 - qtest
    other_row = f"| QEMU on two architectures, or on RV64 or AArch64 only | {other} |\n" if other else ""
    guest = list(COVERAGE.values()).count("Guest fixture")
    mock = list(COVERAGE.values()).count("Linux mock")
    fixtures = list(COVERAGE.values()).count("UDI fixture")
    variants = len(list((ROOT / "drivers").glob("*/**/*.txt"))) - len(actual)
    lines = [f"""# UDI-X driver coverage

This tree has **{len(actual)} driver packages** and {variants} additional property files.
The public suite runs code from **{len(COVERAGE)} packages**. The scope ranges from
a single component to a driver running in a guest kernel. Each package
appears once under its most extensive public check.

**The devices are QEMU's models, or simulated in some other way. A pass is
no test on real hardware.** Runs on boards are in the column "Earlier hardware".

| Public suite | Packages |
|---|---:|
| QEMU on three architectures | {qemu} |
| QEMU on x86-64 only | {x86} |
{other_row}| QEMU device model without a guest CPU (qtest) | {qtest} |
| Guest software fixture on three architectures | {guest} |
| Linux NIC model | {mock} |
| AC100 UDI fixture | {fixtures} |
| Component test | {len(COVERAGE) - qemu - x86 - other - qtest - guest - mock - fixtures} |
| [Compile only](#compile-only-packages) | {len(actual) - len(COVERAGE)} |

## Compile-only packages

The public suite builds these packages and has no runtime tests for them.
The tables below list earlier QEMU, model and hardware results separately.
"""]
    for title, keys in GROUPS.items():
        untested = [key for key in keys.split() if key not in COVERAGE]
        if untested:
            lines.append(f"* **{title}** " + names(untested))
    lines.append(f"""
## How to read the tables

* **Public suite** lists checks you can run from this checkout. **Compile only**
  means the package has no runtime check here. `make drivers` compiles the
  defaults and variants for x86-64 and i686.
* **Earlier run** gives one example from recorded tests for each of
  {len(HISTORY)} packages. For a newer package it is what the test in this tree
  does. QEMU means an emulated device. Model means a synthetic device or
  host fixture. Other earlier runs may use different revisions, profiles and
  test hosts that are unavailable here.
* **Earlier hardware** summarizes physical observations for {len(HARDWARE)} packages.
  The 901 is the Asus Eee PC 901. The AC100 is the Toshiba AC100. A dash
  means no board result is claimed here. These reports do not certify
  this revision or a device family.

Package links point to the default `udiprops.txt`. The description and draft
interfaces refer to that manifest. Tests may exercise a different profile.
For example, the UART test uses the [single-port PCI profile](drivers/udi_uart16550/pci.txt).
Its result covers that emulated card only.

## Running the tests

* **QEMU × 3** runs the same driver on x86-64, RV64 and AArch64 using
  `make check`, `make check-rv64` and `make check-arm64`. **QEMU × 2** means two
  of the three. The [drop-in groups](#drop-in-test-groups) say which.
  Focused targets include `make check-usb`, `make check-usbnet`, `make check-sdcard`,
  `make check-partitions`, `make check-nvme` and `make check-virtio`. Append
  `-rv64` for RISC-V or `-arm64` for AArch64. See the
  [minikernel tests](host/minikernel/README.md) for the scope of each check.
  `make check-display`, `make check-hda` and `make check-serial` run
  display, audio output and serial transfers respectively.
  USB Ethernet covers CDC-ECM and RNDIS. The SD and partition tests issue
  reads only, including recovery from a damaged primary GPT.
* **QEMU x86-64** covers devices on QEMU's PC boards. Use
  `make check-ata` for PIIX IDE and ATAPI, and `make check-pc` for
  the PS/2 controller and CMOS real-time clock. The others have drop-in groups.
* **QEMU RV64** and **QEMU AArch64** cover devices of the `virt` board of that
  architecture.
* **QEMU qtest** runs the driver in a Linux process against a real QEMU device
  model on any of its boards. No guest code runs, and time is virtual. Use
  `make check-qtest`, or `make check-qtest GROUP=NAME` for one test. The
  [qtest host](host/qtest/README.md) explains what such a result means.
* **Guest fixture** runs the RAM disk under the real UDI environment with
  `make check-ramdisk`, `make check-ramdisk-rv64` or `make check-ramdisk-arm64`.
  The storage is software.
* **Linux mock** uses `make mock` to run a UDI driver against a NIC model.
* **UDI fixture** uses a [synchronous test host](tests/ac100/host.c) to call
  driver entry points with modeled registers or USB transfers. Run
  `sh tests/ac100/run.sh` for these five tests. I²C uses the
  [normal controller](drivers/udi_tegra_i2c/normal.txt), not the default DVC.
* **Mouse parser, frame codec, scanout and NVEC** are component tests.
  The [mouse test](drivers/udi_uhid/test.c) checks report descriptors,
  signed motion, wheel and button fields, and malformed input. It exercises
  the parser in isolation. The table counts `udi_uhid` under QEMU.
  `make components` runs them, the UDI fixtures and the shared
  [GPIO tests](drivers/udi_tegra_gpio/PROVENANCE.md) with GCC and Clang.
  GPIO has no separate binding. These checks need no board or firmware.
* `make usb-models` tests the [simulated controllers and peripherals](tests/models/usb/)
  directly. It runs no UDI drivers and adds no packages to the counts.

Draft interfaces can change. They are not part of the UDI specifications, and
neither are the [operations on top of `udi_gio`](META_CATALOGUE.md#part-4-conventions-for-udi_gio)
that other drivers offer. Each package remains experimental.
""")
    for title, keys in GROUPS.items():
        lines.extend([f"## {title}", "",
                      "| Package and function | Public suite | Earlier run | Earlier hardware | Draft interfaces |",
                      "|---|---|---|---|---|"])
        lines.extend(f"| {row(key)} |" for key in keys.split())
        lines.append("")
    lines.extend(["## Drop-in test groups", "",
                  "Each directory under `host/minikernel/groups/` is one test. Its README lists",
                  "the checks. Run it with `make check-NAME`, or `-rv64` or `-arm64` appended.",
                  "", "| Test | Architectures | Packages |", "|---|---|---|"])
    for name, (archs, keys) in DROP_INS.items():
        lines.append(f"| [`{name}`](host/minikernel/groups/{name}/README.md) | "
                     f"{', '.join(ARCHS[arch] for arch in archs)} | "
                     f"{names(keys) or 'None'} |")
    lines.extend(["", "## QEMU qtest tests", "",
                  "Each directory under `tests/qtest/` is one test. Its README lists the checks.",
                  "Run it with `make check-qtest GROUP=NAME`.",
                  "", "| Test | QEMU machines | Packages |", "|---|---|---|"])
    for name, (boards, keys) in QTESTS.items():
        lines.append(f"| [`{name}`](tests/qtest/{name}/README.md) | {', '.join(boards)} | "
                     f"{names(keys)} |")
    lines.append("")
    lines.extend(["## Alternative manifests", "",
                  "These profiles are compile-tested. A result for one profile does not",
                  "establish support for the others.", ""])
    for variant in sorted((ROOT / "drivers").glob("*/*.txt")):
        if variant.name == "udiprops.txt":
            continue
        name = variant.relative_to(ROOT)
        lines.append(f"* [`{name.parent.name}/{name.name}`]({name})")
    lines.extend(["", "## Additional NIC drivers", "",
                  "The Linux mock and drop-in groups also run the reference "
                  f"[DEC 21143 driver]({ELSEWHERE['shrkudi']}) and "
                  f"[Acess2 NE2000]({ELSEWHERE['ne2000']}). "
                  "These live outside `drivers/` and are counted separately.", "",
                  "Regenerate this page with `make inventory` after reviewing the test coverage.", ""])
    return "\n".join(lines)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    page = ROOT / "DRIVERS.md"
    result = render()
    if args.check:
        if not page.is_file() or page.read_text() != result:
            raise SystemExit("DRIVERS.md is stale. Review coverage and run make inventory.")
    else:
        page.write_text(result)
