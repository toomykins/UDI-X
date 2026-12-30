# Changelog

## Unreleased

This is the initial experimental UDI-X collection. The draft interfaces
and host integration points may change.

### Drivers and runtime

- UDI 1.01 reference environment, public headers and class mappers.
- 54 driver packages and nine alternative manifests for storage, networking,
  USB, graphics, sound, input and platform devices.
- 17 draft interfaces, including block I/O, display, input and USB.

### Test hosts and tools

- Standalone x86-64 and RV64 kernels exercising virtio block, virtio network,
  AHCI and e1000 in QEMU.
- Linux userspace NIC models and AC100 component tests.
- Cross-target compile checks, interface layout checks, a generated
  [driver inventory](DRIVERS.md) and two reproducible source archives.

### Known limitations

- Most packages have compile coverage only in the standalone suite.
- AC100 RT3070 Wi-Fi has stopped passing traffic after one to two minutes
  in hardware tests. The frame codec test does not exercise a live link.
- The minikernel writes to attached disks. Use the supplied launcher and
  disposable images only.
