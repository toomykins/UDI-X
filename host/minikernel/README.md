# UDI-X minikernel

This experimental kernel boots directly in QEMU on x86-64 and RV64. It runs the UDI 1.01
reference environment in the guest, binds drivers to PCI devices and tests
storage, networking and USB input.

## Boot and test

From the source root, in a path without spaces, run

```sh
make check
```

The tested host is x86-64 Linux with GNU Make, GCC, GNU binutils, coreutils,
awk, grep, Python 3 and `qemu-system-x86_64` with its standard PC firmware.
The run uses software emulation and QEMU user networking. It needs no root
privileges, hardware passthrough, guest OS image or external code checkout.

The first boot exercises two disks and two network cards. Expect
`MK RESULT: 14 passed, 0 failed`, two successful image checks and
`RUN-QEMU all: PASS`. Each of three USB boots should then report
`MK USB RESULT: 7 passed, 0 failed` and a matching `RUN-QEMU` pass.

Read the serial logs in `build/minikernel/run-<group>/boot.log`. After
building, run `sh host/minikernel/run-qemu.sh <group>` to repeat one
group. Use `all` for the first boot or `virtio`, `em` or `ahci` for a
subset. Use `usb`, `usb-ehci` or `usb-uhci` for a single USB controller.
Rebuild with `make check` after editing sources.

| Driver | Emulated device | Checks |
|---|---|---|
| udi_vioblk | virtio-blk PCI | Block I/O, flush and random writes with readback |
| udi_ahci | ICH9 AHCI with a SATA disk | Block I/O, flush and random writes with readback |
| udi_vionet | virtio-net PCI | ARP and ICMP through QEMU user networking |
| udi_em | Intel e1000 | ARP and ICMP through QEMU user networking |
| udi_xhci | QEMU xHCI | Enumeration, transfers, interrupts and hot-plug |
| udi_ehci | ICH9 EHCI | Same tests on EHCI |
| udi_uhci | PIIX3 UHCI with a USB hub | Same tests through a hub |
| udi_usbd | USB bus | Discover, bind and remove downstream devices |
| udi_umass | USB storage | Read two distinct disks, check bounds and reject stale reads |
| udi_uhid | USB keyboard and mouse | Key and button press/release, signed pointer motion |

**Use only the supplied QEMU launcher with disposable images.** The
guest enables writes after checking the size, tag and sector pattern
of each SATA or virtio scratch disk. The host checks all 2,048 sectors
of each image after shutdown. These tests cover emulated devices only.

## USB hot-plug

Run `make check-usb` or `make check-usb-rv64` for the three USB boots
alone. The launcher uses QEMU's control protocol (QMP) to send input
when the guest is ready. The guest verifies a disk read, a key press,
mouse movement and a click. After unplugging all three devices it checks
that the input mapper saw both removals and that the old disk rejects
reads. The launcher attaches a different disk and new input devices to
the same ports and repeats the test with another key and reversed motion.

The guest checks that the disk mapper refuses writes. QEMU opens both USB
images read-only and the launcher compares them byte for byte after exit.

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
  console, interrupts, PCI enumeration and the tests in `test.c` and `usb.c`.
* `host/minikernel/run_usb.py` drives USB input and device changes over QMP.
* `host/minikernel/osdep/` supplies host services to the common UDI runtime.
* `host/minikernel/mapper/` exposes disk, packet and input operations.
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
