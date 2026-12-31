# UDI-X

UDI-X is a collection of portable C device drivers, a runtime and tools
for the Uniform Driver Interface. It targets UDI 1.01 and adds experimental
device interfaces for storage, networking, USB, display, input and more.

**Experimental.** There are **256 driver packages**. The public suite runs
code from 247 of them, 237 against the device models of QEMU:

| How a package is tested | Packages |
|---|---:|
| In a [guest kernel](host/minikernel/README.md) on x86-64, RV64 and AArch64 | 63 |
| In a guest kernel on x86-64 only | 24 |
| In a guest kernel on two of the three, or on RV64 or AArch64 alone | 12 |
| From a [host process](host/qtest/README.md), on models of other boards. No guest CPU runs | 138 |
| In other ways: a software RAM disk, a mock NIC, fixtures and component tests | 10 |
| [Not at all](DRIVERS.md#compile-only-packages). They are only compiled | 9 |

**A pass with a QEMU model is not a test on real hardware.** Models leave out
timing, electrical faults and parts of the devices. The
[driver list](DRIVERS.md) shows the few packages that have run on a board, and
what was tried. The notes of each driver (`PROVENANCE.md`) say what is untested.

**The new interfaces are drafts of this project.** They are not part of
the UDI specifications and can change. These are 17
[draft metalanguages](META_CATALOGUE.md), and the
[conventions on top of `udi_gio`](META_CATALOGUE.md#part-4-conventions-for-udi_gio)
for I²C, SPI, GPIO, CAN, PWM, converters, sensors, timers and single devices.

[Driver list](DRIVERS.md) · [UDI-X in your kernel](host/kit/GUIDE.md) · [Architecture](ARCHITECTURE.md) ·
[Draft interfaces](META_CATALOGUE.md) · [Contributing](CONTRIBUTING.md) ·
[Changelog](CHANGELOG.md)

## Run the tests

You need Linux on x86-64 and a source path without spaces. On Ubuntu:

```sh
sudo apt-get install git build-essential python3 openssl swtpm qemu-system-x86 \
  ovmf grub-common grub-efi-amd64-bin grub-pc-bin
git clone https://github.com/toomykins/UDI-X.git udi-x
cd udi-x
make -j4 check
```

This boots a small kernel in QEMU once per test: 23 general boots, then the
[drop-in groups](host/minikernel/groups/README.md), 99 on x86-64, 66 on RV64
and 73 on AArch64. Each boot must end in a `RUN-QEMU` pass. No guest OS, root
privileges or physical devices are needed. Use a filesystem with sparse
files. **Never attach a real disk or an image you want to keep.**

| Command | What it does | Also needed on Ubuntu |
|---|---|---|
| `make check-group GROUP=edu` | Build and boot one drop-in group. A good first try | |
| `make check-short` | The general boots and about one driver of each class, in a few minutes. Also with `-rv64`, `-arm64` or `-qtest` appended | As for the whole check |
| `make check-arm64` | The guest tests on AArch64 | `qemu-system-arm qemu-efi-aarch64 gcc-aarch64-linux-gnu` |
| `make check-rv64` | The guest tests on RV64 | `qemu-system-misc gcc-riscv64-unknown-elf` |
| `make check-qtest` | The 136 tests from a host process. `GROUP=pl011` runs one | `qemu-system-arm qemu-system-mips qemu-system-misc qemu-system-ppc qemu-system-sparc` |
| `make drivers` | Check the driver list and the layouts of the draft interfaces, and compile every driver for x86-64 and i686 | `gcc-multilib` |
| `make components` | Component tests of the USB mouse parser, the USB smart card reader and the AC100 packages | `clang libclang-rt-dev` |
| `make usb-models` | Test the simulated USB controllers and devices by themselves | |
| `make mock` | Run three NIC drivers on Linux against NIC models | `gcc-multilib iproute2 iputils-ping`. The TAP checks need TUN/TAP and unprivileged user and network namespaces |

The [minikernel guide](host/minikernel/README.md) has the shorter targets such
as `make check-usb` and `make check-display`. The tests have run with QEMU
8.2.2 only. GitHub runs the short selection for each change, and
[everything](CONTRIBUTING.md#what-github-runs) only when a maintainer starts it.

## Boards

Real boards have clocks, resets, pins and firmware that belong to the host. The
driver's notes say what it expects of them. The
[AC100 packages](DRIVERS.md#ac100-development-packages) are for the Toshiba
AC100 with a Tegra20. The [Tegra EHCI profile](drivers/udi_ehci/TEGRA.md), for
example, needs a powered port with its PHY and clocks already set up. The
AC100's RT3070 Wi-Fi joined a WPA2 network, but the link went silent after one
to two minutes.

## Source layout and archives

* `drivers/` holds the driver packages and `drivers/common/` the code they share.
* `udiref-2001-09-30/` holds the reference environment, public headers,
  metalanguages and class mappers. See the
  [original notice](udiref-2001-09-30/tools/copyrights/msgs/udi_reference).
* `host/minikernel/` is the guest kernel with its tests, and `host/qtest/` the host
  process, with its tests in `tests/qtest/`. A Linux host for real NICs is in
  `udiref-2001-09-30/env/linux-vfio/`.
* `host/microkit/` runs two drivers on seL4, each in an isolated process. One test stops
  the disk driver on purpose and starts it again. This host is
  [experimental](host/microkit/README.md): it was tested only in QEMU with one CPU, a wrong
  DMA address is not contained, and any of the processes can program the timer that all of
  them need. It needs an SDK that is not included.
* `host/kit/` is for your own kernel: one object to link and a few functions to write. The
  guide [UDI-X in your kernel](host/kit/GUIDE.md) goes from the first line of output to a
  disk and a network card, stage by stage. It was tested only in QEMU, on x86.
* `third_party/acess2/` has a driver from [Acess2](third_party/acess2/PROVENANCE.md)
  under [its own terms](third_party/acess2/COPYING), and `third_party/sddf/` three
  headers from [sDDF](third_party/sddf/PROVENANCE.md) for the Microkit host.

`make source` packs all of this into `build/udi-x.tar.gz`. `make demo` packs the
minikernel, its tests and the drivers they use into
`build/udi-x-minikernel.tar.gz`. Both take the files as they are now, with
local edits, and leave out hardware dumps and firmware.

## Licensing

UDI-X's own code is under [BSD-3-Clause](LICENSE). Mark new source files with
`SPDX-License-Identifier: BSD-3-Clause` and an accurate copyright notice.
When changing an existing file, preserve its license and credits.

The UDI reference implementation, imported drivers and a few other files
have their own terms. See the [notice guide](THIRD_PARTY.md) for details.
