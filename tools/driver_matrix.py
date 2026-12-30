#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause
"""Render DRIVERS.md from the default manifests and reviewed test coverage."""
import argparse
from pathlib import Path

from gen_sprops import logical_lines

ROOT = Path(__file__).resolve().parents[1]
GROUPS = {
    "Storage": "ahci ata blkpart nvme ramdisk sd sdhci sdmmc sunxi_mmc vioblk",
    "Networking and radio": "atl1e cdce em rt2800 rtl8168 smsc sun8i_emac ubt ure vionet",
    "USB bus and peripherals": "dwc2 ehci ohci uhci uhid umass usbd uvc xhci",
    "Display, sound and input": "bcm2835_fb bochs_display gma950 hda i8042 vioinput",
    "Platform, serial and time": (
        "bcm2835_rng bcm2835_wdt ec pl011 resnull rtc sun8i_ccu sunxi_rtc sunxi_wdt "
        "uart16550 viorng"
    ),
    "AC100 development packages": (
        "f3307 nvec ramoops rt3070usb tegra_dc tegra_i2c tegra_pwm tegra_rtc"
    ),
}

# A component test exercises a part of a driver, not a UDI binding.
COVERAGE = {
    **dict.fromkeys(("ahci", "em", "vioblk", "vionet"), "QEMU × 2"),
    "rtl8168": "Linux mock",
    "rt3070usb": "Frame codec",
    "tegra_dc": "Scanout",
    "nvec": "Core and adapter",
}

# Historical observations from board reports. Scope matters more than a badge.
HARDWARE = {
    "ata": "901 SSD reads",
    "sdhci": "AC100 1-bit eMMC reads",
    "sdmmc": "AC100 1-bit eMMC reads",
    "atl1e": "901 bring-up",
    "rtl8168": "RTL8168H MAC loopback",
    "ehci": "901 BIOS handoff only",
    "uhci": "901 USB storage path",
    "umass": "901 USB stick MBR read",
    "usbd": "901 enumeration and storage read",
    "gma950": "901 internal display",
    "i8042": "901 keyboard",
    "ec": "901 temperature and hotkey queries",
    "nvec": "AC100 keyboard",
    "rt3070usb": "**Unstable** on AC100 after 1–2 min",
}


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
    return " | ".join([label, title, f'**{COVERAGE.get(key, "Compile only")}**',
                       HARDWARE.get(key, "—"), ", ".join(f"`{x}`" for x in ext) or "—"])


def render():
    manifests = list((ROOT / "drivers").glob("*/udiprops.txt"))
    actual = {f.parent.name for f in manifests}
    expected = ["udi_" + k for keys in GROUPS.values() for k in keys.split()]
    if set(expected) != actual or len(expected) != len(actual):
        raise SystemExit(f"Review driver groups in {__file__}: {sorted(actual ^ set(expected))}")
    if not (COVERAGE.keys() | HARDWARE.keys()) <= {name[4:] for name in actual}:
        raise SystemExit("Coverage references an unknown package")
    qemu = list(COVERAGE.values()).count("QEMU × 2")
    mock = list(COVERAGE.values()).count("Linux mock")
    variants = len(list((ROOT / "drivers").glob("*/**/*.txt"))) - len(actual)
    lines = [f"""# UDI-X driver coverage

The tree has **{len(actual)} driver packages** and {variants} additional property files.

| Standalone coverage | Packages |
|---|---:|
| QEMU on two architectures | {qemu} |
| Linux NIC model | {mock} |
| Component test | {len(COVERAGE) - qemu - mock} |
| Compile only | {len(actual) - len(COVERAGE)} |

{len(HARDWARE)} packages also have historical board reports. These can overlap any row.

The tables below cover each default `udiprops.txt`. Click a package for its
device IDs, interfaces and sources. Alternate manifests can select different
build options and target hardware.

* **QEMU × 2** runs the same driver on x86-64 and RV64 with `make check`
  and `make check-rv64`. Both exercise disk I/O or packet traffic.
* **Linux mock** uses `make mock` to run a UDI driver against a NIC model.
* **Frame codec, scanout, GPIO and NVEC** are component tests in
  `make components`. The shared [GPIO component](drivers/udi_tegra_gpio/PROVENANCE.md)
  is used by NVEC and has no separate binding.
* **Compile only** means the standalone suite has no runtime test for
  that package. `make drivers` compiles defaults and variants for x86-64 and i686.
* **Board reports** describe earlier observations on the Asus Eee PC 901,
  Toshiba AC100 or the indicated device. A dash means no physical test is
  claimed here. These reports do not certify this revision or a device family.

Draft interfaces can change. Each package remains experimental.
"""]
    for title, keys in GROUPS.items():
        lines.extend([f"## {title}", "",
                      "| Package | Function | Standalone test | Board report | Draft interfaces |",
                      "|---|---|---|---|---|"])
        lines.extend(f"| {row(key)} |" for key in keys.split())
        lines.append("")
    lines.extend(["## Alternative manifests", "",
                  "These profiles are compile-tested. Board reports for a default package",
                  "do not establish support for its alternatives.", ""])
    for variant in sorted((ROOT / "drivers").glob("*/*.txt")):
        if variant.name == "udiprops.txt":
            continue
        name = variant.relative_to(ROOT)
        lines.append(f"* [`{name.parent.name}/{name.name}`]({name})")
    lines.extend(["", "## Additional NIC drivers", "",
                  "The Linux mock also runs the reference [DEC 21143 driver]"
                  "(udiref-2001-09-30/driver/shrkudi/udiprops.txt) and "
                  "[Acess2 NE2000](third_party/acess2/UDI/drivers/net_ne2000/udiprops.txt). "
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
