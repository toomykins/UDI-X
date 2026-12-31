# Contributing to UDI-X

Use [issues](https://github.com/toomykins/UDI-X/issues) for bugs, hardware
reports and proposed interfaces. Send changes as pull requests against
`main`. Keep unrelated hardware, interface and formatting changes separate
so reviewers can trace the effect of each patch.

## Start with a working host

Follow the [build instructions](README.md#run-the-kernel), then read the
[walkthrough](ARCHITECTURE.md) for a request from the guest to the device.
Use the supplied QEMU launcher with its disposable disks. For focused
kernel tests run the listed target and its `-rv64` and `-arm64` variants.
The `check-pc` and `check-ata` targets run on x86-64 only.

| Change | Checks to run |
|---|---|
| Portable driver or interface | `make drivers` and `UDI_VARIANTS=1 sh tests/freestanding.sh arm64` |
| Runtime, storage, network or minikernel | `make check`, `make check-rv64` and `make check-arm64` |
| Driver with a [drop-in test group](host/minikernel/groups/README.md) | `make check-group GROUP=NAME`, also with `-rv64` and `-arm64` |
| Driver with a [qtest test](host/qtest/README.md), or its host | `make check-qtest GROUP=NAME`, or `make check-qtest`, and `make check-qtest-faults` |
| Virtio driver or transport | `make check-virtio` |
| Virtio SCSI fault handling | `make check-vioscsi-errors` |
| Display | `make check-display` |
| HD Audio | `make check-hda` |
| Serial ports | `make check-serial` |
| Software RAM disks | `make check-ramdisk` |
| PC IDE or ATAPI | `make check-ata` |
| PC keyboard, mouse or clock | `make check-pc` |
| NVMe | `make check-nvme` |
| SDHCI or SD card handling | `make check-sdcard` |
| SCSI disk driver or partition tables | `make check-partitions` |
| USB Ethernet | `make check-usbnet` |
| USB hot-plug or HID | `make check-usb` |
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
4. Add a focused test, including an error or removal path where possible.
   For a device that QEMU emulates this is a
   [drop-in group](host/minikernel/groups/README.md), a new directory that
   also puts the package in the driver list. If the device exists only on
   boards without a guest kernel, use the [qtest host](host/qtest/README.md).
   Record the exact hardware revision and profile if you tested a board.
5. Add a package without such a group to
   [the inventory generator](tools/driver_matrix.py).
   Leave public coverage at compile only until a test in this tree
   exercises it. Record earlier runs and board observations separately,
   including the profile and limits of each result.
   Run `make inventory` and include the generated [driver list](DRIVERS.md).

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
