# Changelog

## Unreleased

- Exercise PCI OHCI USB hot-plug, two read-only NVMe namespaces, virtio
  input and virtio RNG on both x86-64 and RV64.
- Read SDSC and SDHC cards through PCI SDHCI. Use the same block client
  for MBR, extended partitions, GPT and backup GPT recovery on virtio disks.
- Test USB Ethernet traffic in both CDC-ECM and RNDIS configurations.
- Add focused targets for virtio, NVMe, SD cards, partitions and USB
  Ethernet. The public suite runs 19 drivers in QEMU and checks code from
  28 of the 54 packages.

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
