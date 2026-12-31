# UDI-X

UDI-X is a collection of portable C device drivers, a runtime and tools
for the Uniform Driver Interface. It targets UDI 1.01 and adds experimental
device interfaces for storage, networking, USB, display, input and more.

**Experimental.** The public suite runs code from **46 of 58 packages**.

* **29 drivers** run in a guest against QEMU devices. Of these, 26 run on
  x86-64, RV64 and AArch64. Three require the x86 PC.
* **7 drivers** for Arm boards run against QEMU's device models from a
  [host process](host/qtest/README.md), without a guest CPU.
* **10 packages** have other tests. Fixtures exercise the RAM disk and
  five AC100 drivers, a Linux mock runs one NIC driver and three AC100
  packages have component tests only.
* **[12 packages are compile only](DRIVERS.md#compile-only-packages)**.
  This checkout has no runtime tests for them.

See the **Public suite** column in the [driver inventory](DRIVERS.md) for
each package. Earlier runs and hardware reports are listed separately.

[Driver coverage](DRIVERS.md) · [Architecture](ARCHITECTURE.md) ·
[Draft interfaces](META_CATALOGUE.md) · [Contributing](CONTRIBUTING.md) ·
[Changelog](CHANGELOG.md)

## Run the kernel

On x86-64 Linux, use a source path without spaces. You need GNU Make,
GCC, GNU binutils, coreutils, awk, grep, Python 3 and QEMU for x86.
On Ubuntu, start with

```sh
sudo apt-get install git build-essential python3 qemu-system-x86 seabios
git clone https://github.com/toomykins/UDI-X.git udi-x
cd udi-x
make check
```

The [minikernel](host/minikernel/README.md) runs **229 guest checks in
23 QEMU boots** on x86-64, and then the
[drop-in test groups](host/minikernel/groups/README.md). Each boot must
end in a `RUN-QEMU` pass. It exercises
storage, networking, USB hot-plug, input, entropy, display, audio,
serial ports and a real-time clock. Host checks include disk contents,
screenshots, audio samples and both directions of serial traffic.

The launcher verifies every sector of disposable SATA and virtio disks
after write tests. USB, NVMe, virtio SCSI and partition disks open
read-only. SD cards use temporary snapshots. Use a filesystem that
supports sparse files for the 4 GiB SD card and the 128 GiB IDE test.
**Never attach a real disk or an image you want to keep.** No guest OS,
root privileges, physical devices or additional OS checkout are needed.

## Run on AArch64 or RISC-V

The same UDI environment and portable drivers run on QEMU `virt`.
Each target runs **202 guest checks in 21 boots**. The PIIX IDE, PS/2
and CMOS clock tests require the x86 PC board.

On Ubuntu, install the tools for your chosen target. The AArch64 guest
boots at EL1 on an emulated Cortex-A57.

```sh
sudo apt-get install build-essential python3 qemu-system-arm gcc-aarch64-linux-gnu binutils-aarch64-linux-gnu
make check-arm64
```

The RV64 guest boots in machine mode.

```sh
sudo apt-get install build-essential python3 qemu-system-misc gcc-riscv64-unknown-elf binutils-riscv64-unknown-elf
make check-rv64
```

## Other checks

The focused kernel checks below default to x86-64. Append `-arm64` or
`-rv64` to select a different guest, for example `make check-virtio-arm64`.
Only `check-ata` and `check-pc` are exclusive to x86-64.

| Command | Coverage | Additional host requirements |
|---|---|---|
| `make check-usb` | Test hot-plug on four controllers and both USB Ethernet modes | Same as the corresponding kernel build |
| `make check-usbnet` | Check USB Ethernet with CDC-ECM and RNDIS | Same as the corresponding kernel build |
| `make check-sdcard` | Read SDSC and SDHC cards through PCI SDHCI | Same as the corresponding kernel build |
| `make check-partitions` | Verify MBR, logical partitions, GPT and recovery using the backup GPT | Same as the corresponding kernel build |
| `make check-virtio` | Test all seven virtio drivers in this tree | Same as the corresponding kernel build |
| `make check-nvme` | Read two NVMe namespaces and verify both disk images | Same as the corresponding kernel build |
| `make check-display` | Compare Bochs and virtio GPU screen captures | Same as the corresponding kernel build |
| `make check-hda` | Check Intel HD Audio playback against a WAV recording | Same as the corresponding kernel build |
| `make check-serial` | Transfer binary data through a PCI UART and a virtio console | Same as the corresponding kernel build |
| `make check-ramdisk` | Test four software disks through the block interface | Same as the corresponding kernel build |
| `make check-ata` | Test PIIX IDE disks and ATAPI drives | x86-64 guest and sparse file support |
| `make check-pc` | Test PS/2 keyboard, mouse and CMOS clock | x86-64 guest |
| `make check-group GROUP=edu` | Build and boot one [drop-in test group](host/minikernel/groups/README.md) | Same as the corresponding kernel build |
| `make check-qtest` | Run drivers for Arm boards, and a PCI NIC behind four host bridges, in a [Linux process](host/qtest/README.md) against QEMU's device models. Add `GROUP=NAME` for one test | GCC with ASan and UBSan, and QEMU 8.2 for Arm, PowerPC, SPARC and x86 |
| `make usb-models` | Test six simulated USB controllers and peripherals in isolation | GCC or Clang with ASan and UBSan |
| `make drivers` | Check the inventory, draft interface versions and layouts, then compile default drivers and their variants for x86-64 and i686 | GCC with 32-bit target support |
| `UDI_VARIANTS=1 sh tests/freestanding.sh arm64` | Cross-compile the full driver collection and variants | AArch64 GCC and binutils |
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
* `host/minikernel/` supplies the three QEMU targets. The optional Linux host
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
