# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

"""What only USB drivers have: descriptors and the table of device IDs."""
import re
import struct


def descriptors(port, chip, speed):
    vendor, product = port.usb_ids(chip)
    points = port.endpoints(speed)
    device = struct.pack("<BBHBBBBHHHBBBB", 18, 1, 0x0300 if speed == 3 else 0x0200, 0, 0, 0, 9 if speed == 3 else 64,
                         vendor, product, int(chip, 16), 0, 0, 0, 1)
    body = struct.pack("<9B", 9, 4, 0, 0, len(points), 255, 255, 0, 0)
    for address, kind, size, interval in points:
        body += struct.pack("<BBBBHB", 7, 5, address, kind, size, interval)
    config = struct.pack("<BBHBBBBB", 9, 2, 9 + len(body), 1, 1, 0, 0xA0, 50) + body
    return [f"device {device.hex()}", f"config {config.hex()}"]


def original_ids(originals, name):
    """The names in the original's table, with their numbers from usbdevs."""
    vendors, products = {}, {}
    for line in (originals.root / "sys/dev/usb/usbdevs").read_text().splitlines():
        words = line.split()
        if words[:1] == ["vendor"]:
            vendors[words[1]] = int(words[2], 0)
        elif words[:1] == ["product"]:
            products[words[1], words[2]] = int(words[3], 0)
    found = {}
    for vendor, product in re.findall(r"\{\s*USB_VENDOR_(\w+),\s*USB_PRODUCT_(\w+)\s*\}",
                                      (originals.root / name).read_text()):
        found[f"{vendors[vendor]:04x}:{products[vendor, product[len(vendor) + 1:]]:04x}"] = product
    return found


def ported_ids(udiprops):
    """The device lines. One that also matches other devices or no such device is returned as it is."""
    found = set()
    for line in udiprops.read_text().splitlines():
        ids = [re.search(rf"usb_{part}_id\s+ubit32\s+(\w+)", line) for part in ("vendor", "product")]
        if line.startswith("device"):
            exact = all(ids) and re.fullmatch(r"device \d+ \d+ usb_vendor_id ubit32 \w+ usb_product_id ubit32 \w+ "
                                              r"usb_intfc_class ubit32 (255|0xff)", line.strip())
            found.add("{:04x}:{:04x}".format(*(int(i.group(1), 0) for i in ids)) if exact else line.strip())
    return found
