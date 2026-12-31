# Changelog

## Unreleased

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
