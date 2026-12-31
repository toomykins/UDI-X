# Contributing to UDI-X

Use [issues](https://github.com/toomykins/UDI-X/issues) for bugs, hardware
reports and proposed interfaces. Send changes as pull requests against
`main`. Keep unrelated hardware, interface and formatting changes separate
so reviewers can trace the effect of each patch.

## Start with a working host

Follow the [build instructions](README.md#run-the-tests), then read the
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
| Driver that is [compared with its original](#port-a-driver-without-a-qemu-model) | `make check-portcmp`, with the originals in place |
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
| [Kit for other kernels](host/kit/README.md) | `make check-kit`, with `gcc-multilib` and `clang` |
| Source packaging | `make source demo`, then build from both extracted archives in fresh directories |

Include the commands and results in the pull request. List any skipped
checks and why. Include the first failing log section for a regression.

## What GitHub runs

[The workflow](.github/workflows/portable.yml) runs a short selection for each
pull request and each push to `main`: `make check-short`,
`make check-short-rv64`, `make check-short-arm64`, `make check-short-qtest` and
`make check-short-kit`. It also compiles every driver for x86-64, i686 and
AArch64 and runs `make components usb-models`. A green result does not mean that
all tests have passed, so run the checks of the table yourself.

[tests/short.mk](tests/short.mk) alone decides what is in the selection. A new
test does not have to be in it. If you add one, keep the target at about five
minutes on four processors. `make` stops if a name in the file is no longer in
the tree.

A maintainer starts the full set by hand with *Run workflow* on the Actions
page: `make check`, `make check-rv64`, `make check-arm64` and
`make check-qtest`, each in four parts, and `make mock`. `make check-qtest-faults`,
`make check-microkit` and all of `make check-kit` but its short selection are not
in it. A part also runs on your machine: `make check PART=2/4` takes
every fourth boot from the second on. Parts 1/4 to 4/4 are together the whole
check.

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

### Port a driver without a QEMU model

If you port a driver and QEMU does not emulate its device, use the original as
the reference. [portcmp](host/portcmp/README.md) runs the unmodified original
and your port on the same scripted device and shows where they treat it
differently. Correct the port, or list the difference with its reason. So far
it covers USB network and wireless drivers from OpenBSD.

- `make check-portcmp` compares all ports. The originals are not in this tree.
  Without them it says so, skips the comparison and still succeeds.
- "Matches the original" means that the scenarios showed no difference apart
  from the listed ones. Lines of the original that no scenario reached were not
  compared, and the run lists them.
- It does not mean that the driver works. Both can share a mistake, the scripted
  device is not the real one, and timing races are not found. Only a run on the
  hardware shows that.

### Add a draft interface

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
