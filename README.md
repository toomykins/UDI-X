# UDI-X

UDI-X is a collection of portable C device drivers, a runtime and tools
for the Uniform Driver Interface. It targets UDI 1.01 and adds experimental
device interfaces for storage, networking, USB, display, input and more.

**Experimental.** The public suite runs code from **23 of 54 packages**.
Fourteen drivers run on both QEMU targets, one runs against a Linux NIC model
and eight AC100 packages have driver fixtures or component tests. The
remaining 31 packages have compile checks here. The [inventory](DRIVERS.md)
lists earlier runs for all 54 packages, including hardware reports for 20.

[Driver coverage](DRIVERS.md) · [Architecture](ARCHITECTURE.md) ·
[Draft interfaces](META_CATALOGUE.md) · [Contributing](CONTRIBUTING.md) ·
[Changelog](CHANGELOG.md)

## Run the kernel

On x86-64 Linux, use a source path without spaces. You need GNU Make,
GCC, GNU binutils, coreutils, awk, grep, Python 3 and QEMU for x86.
On Ubuntu, start with

```sh
sudo apt-get install git build-essential python3 qemu-system-x86 seabios
git clone https://github.com/toomykins/udi-x.git
cd udi-x
make check
```

The [minikernel](host/minikernel/README.md) boots nine times in QEMU.
The first boot checks virtio block, AHCI, virtio network and Intel e1000.
Four USB boots exercise storage, keyboard and mouse hot-plug through
xHCI, EHCI, UHCI and OHCI. The other four boots check two NVMe namespaces,
virtio entropy transfers, a virtio keyboard and mouse, and a virtio tablet.
Expect **70 guest checks** and nine `RUN-QEMU` passes per architecture.

The launcher creates disposable SATA and virtio disks and verifies every
sector after the guest writes to them. USB and NVMe images stay read-only.
**Never attach a real disk or an image you want to keep.** No guest OS,
root privileges, physical devices or additional OS checkout are needed.

## Run the same drivers on RISC-V

Install a `riscv64-unknown-elf-` GCC and binutils toolchain plus
`qemu-system-riscv64`. On Ubuntu these are provided by
`gcc-riscv64-unknown-elf`, `binutils-riscv64-unknown-elf` and `qemu-system-misc`.

```sh
make check-rv64
```

The RV64 guest boots in machine mode on QEMU `virt`. It runs the same driver
sources, UDI environment and test program as the x86-64 guest. Each target
has a separate build directory with one serial log per boot.

## Other checks

| Command | Coverage | Additional host requirements |
|---|---|---|
| `make check-usb` or `make check-usb-rv64` | Run the four USB boots on the selected architecture | Same as the corresponding kernel build |
| `make check-virtio` or `make check-virtio-rv64` | Test all four virtio drivers in this tree | Same as the corresponding kernel build |
| `make check-nvme` or `make check-nvme-rv64` | Read two NVMe namespaces and verify both disk images | Same as the corresponding kernel build |
| `make usb-models` | Test six simulated USB controllers and peripherals in isolation | GCC or Clang with ASan and UBSan |
| `make drivers` | Check the inventory, draft interface versions and layouts, then compile default drivers and their variants for x86-64 and i686 | GCC with 32-bit target support |
| `make components` | Test the USB mouse parser, all eight AC100 packages and shared GPIO | GCC, Clang with ARM support, ASan and UBSan |
| `make mock` | Exercise DEC 21143, RTL8029 and RTL8168 NICs in a Linux userspace VFIO mock | Multilib GCC, 32-bit development libraries, Linux headers, iproute2 and ping. TAP checks need TUN/TAP and unprivileged user and network namespaces |
| `make inventory` | Regenerate [DRIVERS.md](DRIVERS.md) after reviewing coverage in `tools/driver_matrix.py` | Python 3 |

The [USB model tests](tests/models/usb/check.sh) cover UHCI, EHCI and xHCI
as well as CDC ECM/NCM, RTL815x and LAN9512 network devices. They exercise
the models directly, including error paths. Only the QEMU USB boots load
the UDI controller drivers.

Run `sh tests/ac100/run.sh` for just the five UDI fixtures. They exercise
the RTC, PWM backlight, persistent log reader, I²C codec probe and F3307
modem interfaces using synthetic devices. The other AC100 tests cover
display, GPIO, NVEC and RT3070 frame handling.

On a physical AC100, RT3070 Wi-Fi joined a WPA2 network and passed traffic
before the link went silent after one to two minutes. The frame codec test
does not exercise the radio.

## Porting Tegra20 devices

The [AC100 packages](DRIVERS.md#ac100-development-packages) use the
device IDs in their manifests. A host must provide the register ranges,
clock configuration, interrupts and ownership guarantees described in
each package's notes. For example, the [Tegra EHCI controller](drivers/udi_ehci/TEGRA.md)
needs a powered USB port with its PHY and clocks already configured.

The [GPIO component](drivers/udi_tegra_gpio/PROVENANCE.md) supplies pin
operations for NVEC. It has no standalone device binding. The optional
[NVEC touch profile](drivers/udi_nvec/touch.txt) needs a host input mapper
that preserves contact slots. Board resource management, firmware and
physical device setup belong to the host.

## Source layout and archives

* `drivers/` holds driver modules and shared device code. Each default
  `udiprops.txt` declares dependencies, sources and device matching rules.
* `udiref-2001-09-30/` holds the reference environment, public headers,
  interface libraries and class mappers. See the [original reference notice](udiref-2001-09-30/tools/copyrights/msgs/udi_reference).
* `host/minikernel/` supplies the two QEMU targets. The optional Linux host
  lives under `udiref-2001-09-30/env/linux-vfio/`.
* `tests/models/` contains NIC and USB models. The Acess2 driver has separate
  [provenance](third_party/acess2/PROVENANCE.md) and [terms](third_party/acess2/COPYING).

Use `make demo` for `build/udi-x-minikernel.tar.gz` or `make source` for
`build/udi-x.tar.gz`. The latter includes the standalone tests and the
experimental collection. Both use the current source files, including
local edits, without relying on Git history. The archives exclude hardware
dumps and firmware.

## Licensing

Use [BSD-3-Clause](LICENSE) for new original UDI-X code. Mark new source
files with `SPDX-License-Identifier: BSD-3-Clause` and an accurate copyright
notice. When changing an existing file, preserve its license and credits.

Many existing UDI-X files use [BSD-2-Clause](LICENSES/BSD-2-Clause.txt).
The UDI reference implementation and imported drivers have their own
terms. See the [notice guide](THIRD_PARTY.md) for details.
