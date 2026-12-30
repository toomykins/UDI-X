# UDI-X minikernel

This experimental kernel boots directly in QEMU on x86-64 and RV64. It runs the UDI 1.01
reference environment in the guest, binds drivers to PCI devices and tests
storage and networking. This is a local review build. Distribution review is pending.

## Boot and test

From the source root, in a path without spaces, run

```sh
make check
```

The tested host is x86-64 Linux with GNU Make, GCC, GNU binutils, coreutils,
awk, grep, Python 3 and `qemu-system-x86_64` with its standard PC firmware.
The run uses software emulation and QEMU user networking. It needs no root
privileges, hardware passthrough, guest OS image or external code checkout.

Expect `MK RESULT: 14 passed, 0 failed` followed by two successful image checks
and `RUN-QEMU all: PASS`. Read the serial log in
`build/minikernel/run-all/boot.log`. To isolate a device group, use
`sh host/minikernel/run-qemu.sh virtio`, `em` or `ahci` after building.
Use `make check` to rebuild after editing sources.

| Driver | Emulated device | Checks |
|---|---|---|
| udi_vioblk | virtio-blk PCI | Block I/O, flush and random writes with readback |
| udi_ahci | ICH9 AHCI with a SATA disk | Block I/O, flush and random writes with readback |
| udi_vionet | virtio-net PCI | ARP and ICMP through QEMU user networking |
| udi_em | Intel e1000 | ARP and ICMP through QEMU user networking |

The launcher creates disposable disks under the build directory. The kernel
writes to every supported disk it finds. **Use only the supplied QEMU launcher
with scratch disks.** After shutdown the host checks the full disk images.
Passing here establishes behavior under emulation only.

## RV64 on QEMU virt

Run `make check-rv64` with `riscv64-unknown-elf-gcc`, the matching binutils
and `qemu-system-riscv64`. Set `CROSS_COMPILE` to change the tool prefix.
After the build, `MK_ARCH=rv64 sh host/minikernel/run-qemu.sh virtio`
runs just the virtio pair. The other device groups work the same way.
Logs are under `build/minikernel-rv64/run-<group>/boot.log`.

The RV64 boot path expects QEMU's fixed `virt` layout, one hart, 256 MiB
and `-bios none`. It uses machine mode, the 10 MHz timer, an NS16550 UART
and a PLIC. The kernel assigns root-bus PCI BARs through ECAM and maps the
four PCI interrupt inputs to logical lines 8–11. It uses no supervisor
firmware or device tree parser. Support is limited to this emulated board.
The x86-64 guest uses multiboot, firmware-assigned BARs and the PC PIC.

## Where to start reading

* `host/minikernel/kernel/` contains the boot code, memory allocator,
  console, interrupts, PCI enumeration and test program in `test.c`.
* `host/minikernel/osdep/` supplies host services to the common UDI runtime.
* `host/minikernel/mapper/` exposes block and packet operations to the kernel.
  The shared SCSI disk implementation is in `udiref-2001-09-30/mapper/common/disk/`.
* `tools/gen_sprops.py` builds the static module table from driver properties.
* `udiref-2001-09-30/` contains the reference code, headers and interface libraries.
  See its original notice in `tools/copyrights/msgs/udi_reference` under that directory.
* `drivers/` contains the unmodified driver sources and supporting code.
  Individual source notices and provenance files remain in place.

## Licensing

The source root contains `LICENSE` for new original UDI-X code,
`LICENSES/BSD-2-Clause.txt` for existing two-clause project code and
`THIRD_PARTY.md` for the reference implementation and imported material.
Preserve the notices in the files you use.
