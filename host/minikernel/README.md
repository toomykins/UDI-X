# UDI-X minikernel

This experimental kernel boots directly in QEMU on x86-64 and RV64. It runs the UDI 1.01
reference environment in the guest, binds drivers to PCI devices and tests
storage, networking, input and entropy transfers.

## Boot and test

From the source root, in a path without spaces, run

```sh
make check
```

The tested host is x86-64 Linux with GNU Make, GCC, GNU binutils, coreutils,
awk, grep, Python 3 and `qemu-system-x86_64` with its standard PC firmware.
The run uses software emulation and QEMU user networking. It needs no root
privileges, hardware passthrough, guest OS image or external code checkout.

Expect **14 boots and 130 guest checks** per architecture with the default
stress settings. Each boot must report zero failed checks and a matching
`RUN-QEMU` pass. The launcher also checks guest exit status and validates
the disk images.

| Group | Guest checks | What runs |
|---|---:|---|
| `all` | 14 | Two disks and two network cards |
| `usb`, `usb-ehci`, `usb-uhci`, `usb-ohci` | 7 each | USB hot-plug on xHCI, EHCI, UHCI and OHCI |
| `usb-net`, `usb-rndis` | 6 each | USB Ethernet over CDC-ECM and RNDIS |
| `partitions`, `gpt-backup` | 20 each | MBR and GPT disks with intact or damaged primary GPT |
| `sdcard` | 8 | SDSC and SDHC on two controllers |
| `nvme` | 7 | Two namespaces |
| `viorng` | 6 | Entropy transfers |
| `vioinput`, `viotablet` | 7 and 8 | Keyboard and mouse, then tablet |

Read the serial logs in `build/minikernel/run-<group>/boot.log`. After
building, run `sh host/minikernel/run-qemu.sh <group>` to repeat one
group. The `all` group runs just the first boot. Use `virtio`, `em` or
`ahci` for a subset of that boot. Rebuild with `make check` after editing
sources.

| Driver | Emulated device | Checks |
|---|---|---|
| udi_vioblk | virtio-blk PCI | Block I/O, flush and random writes with readback |
| udi_ahci | ICH9 AHCI with a SATA disk | Block I/O, flush and random writes with readback |
| udi_vionet | virtio-net PCI | ARP and ICMP through QEMU user networking |
| udi_em | Intel e1000 | ARP and ICMP through QEMU user networking |
| udi_nvme | PCI NVMe with two namespaces | Verify every block, capacity, bounds, write refusal and interrupts |
| udi_sdhci | Two PCI SDHCI controllers | Interrupts and ADMA2 transfers |
| udi_sdmmc | 16 MiB SDSC and 4 GiB SDHC | Card capacity, byte and block addressing, single and multiblock reads |
| udi_sd | SCSI disks on virtio block | Read-only media, capacity and data |
| udi_blkpart | MBR, extended and GPT partitions | Discovery, offsets, range errors and backup GPT recovery |
| udi_viorng | virtio RNG PCI | Check read lengths, byte sequence, buffer guards and write refusal |
| udi_vioinput | virtio keyboard, mouse and tablet | Check key and button transitions, relative and absolute coordinates |
| udi_xhci | QEMU xHCI and NEC xHCI | Enumeration, transfers, interrupts and hot-plug |
| udi_ehci | ICH9 EHCI | Same tests on EHCI |
| udi_uhci | PIIX3 UHCI with a USB hub | Same tests through a hub |
| udi_ohci | PCI OHCI with three root ports | Same tests plus full-speed enumeration on each port |
| udi_usbd | USB bus | Discover, bind and remove downstream devices |
| udi_umass | USB storage | Read two distinct disks, check bounds and reject stale reads |
| udi_cdce | USB Ethernet on NEC xHCI | Protocol selection, MAC address, ARP, ICMP and frame lengths |
| udi_uhid | USB keyboard and mouse | Key and button press/release, signed pointer motion |

**Use only the supplied QEMU launcher with disposable images.** The
guest enables writes after checking the size, tag and sector pattern
of each SATA or virtio scratch disk in the first boot. The host checks all 2,048 sectors
of each image after shutdown. These tests cover emulated devices only.

## SD cards

Run `make check-sdcard` or `make check-sdcard-rv64`. The launcher creates
two sparse images with distinct patterns at the beginning, middle and
end. The guest checks 12 reads per card, ranging from one to 128 sectors,
including the last sector of the SDHC card at LBA 8,388,607. It checks
interrupts, rejects reads past the end and reads the last sector again.

QEMU requires writable media for its SD card device. The launcher gives
each card a temporary snapshot and checks the original image after exit.
The block client issues reads only. This test covers ADMA2 transfers and
leaves SDMA, programmed I/O, eMMC and card removal untested.

## Partitions

Run `make check-partitions` or `make check-partitions-rv64`. Each boot
attaches two read-only virtio disks. One has two primary MBR partitions
and two logical partitions linked by extended boot records. The other
has three GPT partitions. In `gpt-backup` the primary header fails its
CRC check and the primary entry array is empty. The launcher requires
the driver to report that it used the backup.

The guest reads both whole disks and all seven partitions, verifies
offsets against the sector contents and reports a CRC-32 for each disk.
The launcher compares these with checksums of the original images and
checks both images byte for byte. On both the SD and partition boots,
`udi_blkpart` rejects past-end requests before they reach the disk or
card driver. The guest checks that the destination stays untouched.

## NVMe namespaces

Run `make check-nvme` or `make check-nvme-rv64`. One controller exposes
two read-only namespaces of 2,048 and 3,072 sectors. The guest identifies
them by their contents and capacity, reads every sector and repeats the
last read as a single block. The SCSI mapper rejects out-of-range reads
and writes to the unarmed disks. Those checks stop at the mapper. The
host compares both complete images with their originals after shutdown.

## Virtio devices

Run `make check-virtio` or `make check-virtio-rv64` for four boots.

* `virtio` pairs the block and network drivers.
* `viorng` reads a known byte stream from a file through QEMU's RNG
  device and the UDI GIO client. The guest compares 39 nonempty reads
  of 1 to 12,289 bytes with the expected sequence. It checks buffer
  boundaries, an empty read and a rejected write. This tests the
  transport. The deterministic data is unsuitable as entropy.
* `vioinput` checks key and button presses and releases with motion in
  both directions. `viotablet` checks absolute coordinates at an interior
  point and a corner, then button events at each point. Both tests verify
  the event flags and interrupts. Separate boots keep pointer routing
  unambiguous.

## USB hot-plug

Run `make check-usb` or `make check-usb-rv64` for the four hot-plug
boots and both Ethernet boots. For hot-plug, the launcher uses QEMU's
control protocol (QMP) to send input
when the guest is ready. The guest verifies a disk read, a key press,
mouse movement and a click. After unplugging all three devices it checks
that the input mapper saw both removals and that the old disk rejects
reads. The launcher attaches a different disk and new input devices to
the same ports and repeats the test with another key and reversed motion.

The guest checks that the disk mapper refuses writes. QEMU opens both USB
images read-only and the launcher compares them byte for byte after exit.

## USB Ethernet

Run `make check-usbnet` or `make check-usbnet-rv64`. Both boots use
QEMU's `usb-net` behind NEC xHCI. The default kernel selects CDC-ECM.
The `mk-rndis` kernel selects RNDIS through the USB bus driver's
`USBD_RNDIS_FIRST` option. The launcher checks the protocol, driver
bindings and MAC address. The guest exchanges ARP and ICMP traffic
with the emulated gateway, checks nine frame lengths from 63 to 1,514
bytes without retries and runs two rounds of 100 echoes by default.
These boots do not test NCM, link notifications or Ethernet hot-plug.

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
  console, interrupts and PCI enumeration. Start with `test.c` for test
  selection and USB Ethernet. Other tests live in `usb.c`, `input.c`,
  `nvme.c`, `rng.c`, `sdcard.c` and `partitions.c`.
* `host/minikernel/run_qmp.py` drives input and USB device changes over QMP.
* `host/minikernel/osdep/` supplies host services to the common UDI runtime.
* `host/minikernel/mapper/` exposes disk, packet, input and entropy operations.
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
