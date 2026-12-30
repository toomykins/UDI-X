# Contributing to UDI-X

Use [issues](https://github.com/toomykins/udi-x/issues) for bugs, hardware
reports and proposed interfaces. Send changes as pull requests against
`main`. Keep unrelated hardware, interface and formatting changes separate
so reviewers can trace the effect of each patch.

## Start with a working host

Follow the [build instructions](README.md#run-the-kernel), then read the
[walkthrough](ARCHITECTURE.md) for a request from the guest to the device.
Use the supplied QEMU launcher with its disposable disks.

| Change | Checks to run |
|---|---|
| Portable driver or interface | `make drivers` |
| Runtime, storage, network or minikernel | `make check` and `make check-rv64` |
| Virtio driver or transport | `make check-virtio` and `make check-virtio-rv64` |
| Virtio SCSI fault handling | `make check-vioscsi-errors` and `make check-vioscsi-errors-rv64` |
| Display | `make check-display` and `make check-display-rv64` |
| HD Audio | `make check-hda` and `make check-hda-rv64` |
| Serial ports | `make check-serial` and `make check-serial-rv64` |
| Software RAM disks | `make check-ramdisk` and `make check-ramdisk-rv64` |
| PC IDE or ATAPI | `make check-ata` |
| PC keyboard, mouse or clock | `make check-pc` |
| NVMe | `make check-nvme` and `make check-nvme-rv64` |
| SDHCI or SD card handling | `make check-sdcard` and `make check-sdcard-rv64` |
| SCSI disk driver or partition tables | `make check-partitions` and `make check-partitions-rv64` |
| USB Ethernet | `make check-usbnet` and `make check-usbnet-rv64` |
| USB hot-plug or HID | `make check-usb` and `make check-usb-rv64` |
| USB device model | `make usb-models` and `make usb-models CC=clang` |
| AC100 component or USB mouse parser | `make components` |
| Linux host or NIC model | `make mock` |
| Source packaging | `make source demo`, then build from both extracted archives in fresh directories |

Include the commands and results in the pull request. List any skipped
checks and why. Include the first failing log section for a regression.

## Add a driver

1. Create a directory under `drivers/`. Start with a manifest for one
   supported configuration. List its sources, required interfaces, bind
   operations and narrow device matches. Keep other hardware profiles in
   separate property files.
2. Use the UDI APIs for device access and completion. Keep OS policy in
   the host or mapper. Document resource ownership, reset behavior and
   how pending operations finish during unbind.
3. Record hardware references, source origins, upstream revisions, notices
   and test limits in `PROVENANCE.md`. Explain which code was ported and
   which documents supplied hardware facts. Keep firmware out of the tree.
4. Add the package to [the inventory generator](tools/driver_matrix.py).
   Leave public coverage at compile only until a test in this tree
   exercises it. Record earlier runs and board observations separately,
   including the profile and limits of each result.
   Run `make inventory` and include the generated [driver list](DRIVERS.md).
5. Add a focused test, including an error or removal path where possible.
   Record the exact hardware revision and profile if you tested a board.

For a new draft interface, document its version, control-block ownership
and completion rules. Check the [catalogue](META_CATALOGUE.md) and update
the layout tests alongside the headers.

## Report hardware results

Give the board model, device IDs, driver manifest, commit, host, toolchain
and actions tested. Distinguish probe, successful I/O, sustained traffic
and recovery. Say how long the test ran and which features remain untested.
Remove serial numbers, addresses and unrelated data from logs.

## Licensing

Use `SPDX-License-Identifier: BSD-3-Clause` and an accurate copyright
notice for new original files. Preserve the terms and credits of existing
files. For an import, include its upstream license and document local
changes. See [LICENSE](LICENSE) and [THIRD_PARTY.md](THIRD_PARTY.md).
