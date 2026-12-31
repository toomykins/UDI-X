# Changelog

## Unreleased

The collection grows from 57 to 256 driver packages. The public suite now
runs code from 247 of them, 237 against QEMU's device models. Nothing new was
tested on real hardware.

### Drivers and tests

- Add 199 drivers for devices that QEMU emulates: 20 for storage, 25 for
  networking, 4 for USB, 29 for display, sound and input, and 121 for buses,
  serial ports, timers, clocks, GPIO, watchdogs and other platform devices. The
  [driver list](DRIVERS.md) has them all, and `PROVENANCE.md` in each package
  gives the sources and the limits.
- One of them, [`udi_fwfb`](drivers/udi_fwfb/PROVENANCE.md), draws on a framebuffer that
  firmware or a boot loader has set up. `make fwfb-usb` builds a
  [USB image](host/minikernel/groups/fwfb/README.md#on-a-real-pc) to try it on a PC with UEFI.
  It has run in QEMU only.
- Add [drop-in test groups](host/minikernel/groups/README.md) to the minikernel.
  A test is a new directory. There are 111. `make check` now takes 387 boots on
  x86-64, `make check-rv64` 236 and `make check-arm64` 256. `make check-group`
  builds and boots one group.
- Add a [qtest host](host/qtest/README.md), which runs drivers in a Linux process
  against the devices of boards without a guest kernel. No guest CPU runs.
  `make check-qtest` has 136 tests on 105 QEMU machines, and
  `make check-qtest-faults` shows that they can fail.
- Ten of the 19 packages that were compile only now run in one of the two. Nine
  are left.
- Add the [Microkit host](host/microkit/README.md). It runs `udi_pl011` and `udi_vioblk` on
  seL4, isolated from their clients. Disks are offered through the block queue of sDDF. One
  test stops the disk driver 100 times under load and starts it again. This host is
  experimental: it was tested only in QEMU with one CPU, a wrong DMA address is not
  contained, and any protection domain can program the timer. `make check-microkit` needs
  the Microkit SDK.
- Add a [kit for other kernels](host/kit/README.md). A kernel without threads or
  interrupts links one object and writes one to three functions. The kit checks each stage
  and names what is missing or wrong. The six stages are memory, time, a serial port, the
  list of PCI devices, a disk and a network card. A [guide](host/kit/GUIDE.md) explains
  them. It was tested only in QEMU, on x86-64 and i686. `make check-kit`.
- The minikernel's serial client unbinds from a port before it refuses it. The driver of a
  second port went on to use a closed channel.

### Draft interfaces

- Drivers for I²C, SPI, GPIO, CAN, PWM, converters, sensors, timers and some
  single devices offer [operations on top of `udi_gio`](META_CATALOGUE.md#part-4-conventions-for-udi_gio).
  They are drafts of this project and not part of the UDI specifications.
- The layouts of the 17 draft metalanguages have not changed.

### Fixed in the reference environment

- Regions leaked when a bind failed in a callback, a region freed in one was still
  on the timer's list, and the removal of a device could end a bind of another
  driver in freed memory.
- A driver that refused one device was unloaded with its working instances, one
  that refused two was never finished loading, and a bus was unloaded when
  its last child was refused.
- Control blocks of two metalanguages with the same number were mixed up.
- `udi_scsi_ctl_ack` always arrived with status 0.
- `udi_buf_read` returned wrong bytes from a buffer that was written shorter and
  then longer again.
- `UDI_PIO_LOAD_IMM` lost the upper half of an 8-byte value.
- Matching devices to drivers takes much less time at boot.

### Fixed in existing drivers

- Many drivers left control blocks, channels, DMA pages or interrupts behind at
  unbind or after a failed bind. The tests now check for this.
- `udi_xhci`, `udi_ehci`, `udi_sdhci`, `udi_ahci`, `udi_ata` and the Allwinner
  drivers support more controllers, `udi_uart16550` cards with several ports,
  `udi_vioserial` several ports, `udi_umass` 16 units and CD drives,
  `udi_uhid` tablets, and `udi_vioinput` touch screens.
- The seven virtio drivers of 0.2.0 are now tested on virtio-MMIO too. Several
  report a failure when the device breaks the queue rules.
- `udi_hda` keeps its place in a stream across STOP and START.
- The reference DEC 21143 driver and the Acess2 NE2000 driver check received
  frames and leave the bus at unbind. Both run in the minikernel.
- `udi_ure` sets up the MAC again after each link change, reports a chip that does
  not get ready, and waits as long as its original. Not tried on an adapter.
- `udi_rt3070usb` goes on after a single failed USB transfer instead of ending the
  link, and has other corrections from the comparison below. None was tried on the
  adapter, and [why the link is lost](drivers/udi_rt3070usb/PROVENANCE.md#which-cause)
  after 1 to 2 minutes is still unknown.

### Tools

- [portcmp](host/portcmp/README.md) runs a ported driver and its unmodified original
  on the same scripted device and compares what they do. `make check-portcmp` does
  so for `udi_ure` and `udi_rt3070usb`. The originals have to be downloaded: they are
  not in the tree. [A match does not mean that a driver works](CONTRIBUTING.md#port-a-driver-without-a-qemu-model).
- `make demo` names the full source where a document refers to a file that the
  archive leaves out. It and `make source` list all broken links at once.
- `make check-short`, also with `-rv64`, `-arm64`, `-qtest` or `-kit`, runs a short
  selection, and `PART=K/N` one part of a whole check. GitHub now runs the
  short selection for each change and [everything](CONTRIBUTING.md#what-github-runs)
  only when started by hand. The new workflow has not run on GitHub yet.

### Known limitations

- A QEMU model does not show how a driver behaves on real hardware. The qtest
  host also compiles each driver for a 64-bit little-endian PC only.
- The tests have run with QEMU 8.2.2 only.
- [Nine packages](DRIVERS.md#compile-only-packages) have compile checks only.

### License

- UDI-X's own code moves from BSD-2-Clause to [BSD-3-Clause](LICENSE).
  Imported code keeps its terms, and [THIRD_PARTY.md](THIRD_PARTY.md) lists
  the exceptions. Versions 0.1.0 and 0.2.0 keep the terms they were published
  under.

## 0.2.0 (experimental)

The minikernel now runs **633 guest checks in 65 QEMU boots** across
x86-64, RV64 and AArch64. The collection grows from 54 to 57 packages.

### Drivers and tests

- Boot the minikernel on AArch64 with `make check-arm64`. Run 202 checks
  in 21 boots on QEMU `virt` and cross-compile the full driver collection.
- Exercise PCI OHCI USB hot-plug, two read-only NVMe namespaces, virtio
  input and virtio RNG on x86-64, RV64 and AArch64.
- Read SDSC and SDHC cards through PCI SDHCI. Use the same block client
  for MBR, extended partitions, GPT and backup GPT recovery on virtio disks.
- Test USB Ethernet traffic in both CDC-ECM and RNDIS configurations.
- Add read-only virtio SCSI, a single-port virtio console and a 2D
  virtio GPU driver. Test all seven virtio drivers on all three guests.
- Compare Bochs and virtio scanout with expected pixels. Check Intel HD
  Audio playback against recorded samples. Exercise the 16550 driver
  with a single-port PCI profile and reject requests above its advertised
  maximum baud rate. Test RAM disks in a software fixture.
- Exercise PIIX IDE, ATAPI, PS/2 and the CMOS clock on x86-64. Fix ATAPI
  error handling for out-of-range reads and empty drives.
- Add focused Make targets and share boots between overlapping checks.
  The public suite now exercises 28 drivers on emulated hardware and
  runs code from 38 of the 57 packages overall.

### Known limitations

- [19 packages](DRIVERS.md#compile-only-packages) have compile checks only.
  Hardware reports are historical. No physical devices were retested for
  this release.
- The Arm guest targets a fixed QEMU `virt` configuration with a Cortex-A57
  and GICv2. Board discovery and 32-bit Arm guests remain outside its scope.
- The three new virtio drivers use PCI. SCSI supports one read-only disk,
  the console supports one port and the GPU provides one 640×480 2D output.
- The AC100 RT3070 frame test covers the codec only. Earlier board tests
  lost the Wi-Fi link after one to two minutes.

## 0.1.0 (experimental)

This is the initial experimental UDI-X collection. The draft interfaces
and host integration points may change.

### Drivers and runtime

- UDI 1.01 reference environment, public headers and class mappers.
- 54 driver packages and nine alternative manifests for storage, networking,
  USB, graphics, sound, input and platform devices.
- 17 draft interfaces, including block I/O, display, input and USB.

### Test hosts and tools

- Standalone x86-64 and RV64 kernels exercising virtio block, virtio network,
  AHCI and e1000 in QEMU. The host verifies every sector after stress writes.
- USB disk reads, keyboard and mouse input, removal and reconnection
  through xHCI, EHCI and UHCI on both targets.
- Six standalone USB controller and network device model tests.
- Linux userspace NIC models and AC100 component tests.
- A synchronous UDI test host for the AC100 RTC, PWM, persistent log,
  normal I²C and F3307 drivers. All eight AC100 packages now have public
  driver or component checks.
- USB mouse report parser tests and historical AC100 hardware results for
  USB video, mouse input and Bluetooth discovery.
- Cross-target compile checks, interface layout checks, a generated
  [driver inventory](DRIVERS.md) and two reproducible source archives.

### Known limitations

- The public suite compiles 35 packages without running them. The
  [inventory](DRIVERS.md) lists earlier runs and hardware reports separately.
- AC100 RT3070 Wi-Fi has stopped passing traffic after one to two minutes
  in hardware tests. The frame codec test does not exercise a live link.
- The minikernel writes to SATA and virtio scratch disks. Use the supplied launcher and
  disposable images only.
