# UDI-X minikernel

This experimental kernel boots directly in QEMU on x86-64, RV64 and
AArch64. It runs the UDI 1.01 reference environment in the guest,
binds drivers to emulated devices and tests them.

All results are for QEMU's device models and a software RAM disk, not for real
hardware. The draft interfaces that the tests use, among them the operations
on top of `udi_gio`, are made by this project and are not part of the UDI
specifications.

## Boot and test

From the source root, in a path without spaces, run

```sh
make check
```

The tested host is x86-64 Linux with GNU Make, GCC, GNU binutils, coreutils,
awk, grep, Python 3 and `qemu-system-x86_64` 8.2.2 with its standard PC
firmware. Some drop-in groups also need `openssl`, `swtpm` and QEMU's modules
for D-Bus audio and QXL. On Ubuntu the modules come with QEMU unless you install
it with `--no-install-recommends`. They are in `qemu-system-modules-opengl` and
`qemu-system-modules-spice`. The `fwfb` group needs `ovmf`, `grub-common`,
`grub-efi-amd64-bin` and `grub-pc-bin`, and on AArch64 `qemu-efi-aarch64`. The
run uses software emulation and QEMU user networking. It needs no root
privileges, hardware passthrough, guest OS image or external code checkout.

With the default stress settings, the groups below take **23 boots and 229 guest
checks** on x86-64, and **21 boots and 202 checks** each on RV64 and AArch64.
`make check` then boots the drop-in groups, the directories in
`host/minikernel/groups/`: 99 on x86-64, 66 on RV64 and 73 on AArch64, most with
several variants. Each has a `README.md`, and `DRIVERS.md` in the full tree
lists them. `make -j4 check` runs four boots at a time. Each boot must report
zero failed checks and a matching `RUN-QEMU` pass. The launcher also checks
guest exit status and validates the disk images.

Run `make check-arm64` or `make check-rv64` for the other guests. Append the
same suffix to any focused check except `check-pc` and `check-ata`, for
example `make check-display-arm64`. Each architecture has a separate build
directory so the checks can run together.

`make check-short` runs the general boots and about one drop-in group for each
class of device. `tests/short.mk` lists them. `make check PART=1/4` takes every
fourth boot from the first on, so that four machines can share the whole check.
Both work with `-rv64` and `-arm64` too.

The general boots, as names for `run-qemu.sh`:

| Group | Guest checks | What runs |
|---|---:|---|
| `all` | 14 | Two disks and two network cards |
| `usb`, `usb-ehci`, `usb-uhci`, `usb-ohci` | 7 each | USB hot-plug on xHCI, EHCI, UHCI and OHCI |
| `usb-net`, `usb-rndis` | 6 each | USB Ethernet over CDC-ECM and RNDIS |
| `partitions`, `gpt-backup` | 20 each | MBR and GPT disks with intact or damaged primary GPT |
| `pc` | 11 | PS/2 controller and CMOS clock on x86-64 only |
| `vioscsi` | 7 | Read-only SCSI disk and unbind during I/O |
| `vioserial`, `uart` | 13 and 21 | Virtio console and PCI UART |
| `ata` | 16 | PIIX IDE and ATAPI on x86-64 only |
| `ramdisk` | 6 | Four software disks |
| `bochs`, `viogpu` | 9 each | Display modes and screen contents |
| `hda` | 7 | HD Audio playback |
| `sdcard` | 8 | SDSC and SDHC on two controllers |
| `nvme` | 7 | Two namespaces |
| `viorng` | 6 | Entropy transfers |
| `vioinput`, `viotablet` | 7 and 8 | Keyboard and mouse, then tablet |

Read the serial logs in `build/minikernel/run-<group>/boot.log`. After
building, run `sh host/minikernel/run-qemu.sh <group>` to repeat one
group. The `all` group runs just the first boot. Use `virtio`, `em` or
`ahci` for a subset of that boot. Rebuild with `make check` after editing
sources. It compiles only what changed.

Focused targets such as `make check-usb` run the boots named below and the
drop-in groups for the same kind of device. `make -n check-usb` lists them.

A new test should be a drop-in group. It needs no change to the kernel, the
build script or the launcher. See `host/minikernel/groups/README.md`.
`make check-group GROUP=edu` builds and boots one such group quickly.

These drivers run in the general boots. The drop-in groups test more
devices and options of many of them.

| Driver | Emulated device | Checks |
|---|---|---|
| udi_i8042 | PC PS/2 controller | Key, button and motion reports, IRQs 1 and 12 |
| udi_rtc | PC CMOS clock | Time, leap day and alarm |
| udi_vioscsi | virtio SCSI PCI | Disk reads, residuals, command errors and teardown |
| udi_viogpu | virtio GPU PCI | Rectangle uploads, bounds, blanking and restore |
| udi_vioserial | virtio console PCI | Full duplex, backpressure, interrupts and rebind |
| udi_uart16550 | Single-port PCI serial card | Send and receive binary data |
| udi_ata | PC PIIX3 IDE | Disk and optical reads, LBA48, empty drive, interrupts and sense data |
| udi_ramdisk | Software fixture | Sparse reads, isolation, writes, flushes, discard and zeroes |
| udi_bochs_display | Bochs DISPI | Modes, pixel formats, mapping and page flipping |
| udi_hda | Intel HD Audio | PCM playback, stream control, volume, mute and resampling |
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
of each image after shutdown. All tests use emulation or software fixtures.

## ATA and ATAPI on the PC

Run `make check-ata` on x86-64. The guest uses the PIIX3 IDE controller,
its primary and secondary ports and IRQs 14 and 15. Two disks share the
primary channel. The second is a sparse file just over 128 GiB so the
guest can read across the 28-bit sector limit. Only the test regions
occupy storage on filesystems with sparse file support. The secondary
channel has a CD and a second drive with no disc.

The mapper blocks writes and out-of-range reads. The guest also sends
SCSI commands directly through the mapper to test the driver's write
refusal and verify the sense data for past-end reads and absent media.
QEMU opens the two disposable IDE disks writable. The launcher checks
their contents and the read-only CD image after exit.

## Software RAM disks

Run `make check-ramdisk`. A PCI test device
in slot 6 tells the minikernel to expose the RAM disk's synthetic bridge
identity. The driver stores data in memory. All four disks initially read
as zero. The test writes different data to the same offset on each disk,
flushes it, checks that the units are independent and verifies the ranges
affected by discard and write-zeroes. Three disks have 512-byte sectors
and one has 4 KiB sectors. The block client permits changes only in this
fixture and only for units identified as RAM disks.

## SD cards

Run `make check-sdcard`. The launcher creates
two sparse images with distinct patterns at the beginning, middle and
end. The guest checks 12 reads per card, ranging from one to 128 sectors,
including the last sector of the SDHC card at LBA 8,388,607. It checks
interrupts, rejects reads past the end and reads the last sector again.

QEMU requires writable media for its SD card device. The launcher gives
each card a temporary snapshot and checks the original image after exit.
The block client issues reads only. This boot covers ADMA2 transfers and
leaves SDMA, programmed I/O, eMMC and card removal untested.

## Partitions

Run `make check-partitions`. Each boot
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

Run `make check-nvme`. One controller exposes
two read-only namespaces of 2,048 and 3,072 sectors. The guest identifies
them by their contents and capacity, reads every sector and repeats the
last read as a single block. The SCSI mapper rejects out-of-range reads
and writes to the unarmed disks. Those checks stop at the mapper. The
host compares both complete images with their originals after shutdown.

## Virtio devices

Run `make check-virtio`. It has seven general boots.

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
* `vioscsi` checks all 4,096 sectors of a read-only disk, capacity, residual
  byte counts, sense data, malformed commands, write refusal, interrupts and
  driver unbind with a read outstanding. The driver serves target 0, LUN 0, with
  one command at a time and at most 64 KiB per transfer. The `sr` group has a CD
  drive there. The disk is rate-limited so the last command stays in flight
  until unbind starts.
* `viogpu` and `vioserial` run the display and serial tests below.

Run `make check-vioscsi-errors` for two optional fault tests. Each
expects one specific guest failure and a nonzero guest exit status.
`vioscsi-badimage` changes block 3,000 and `vioscsi-nodisk` omits the disk.
Look for a launcher pass for each fault.

## Serial ports

Run `make check-serial`. The two general boots use a local socket pair for data
and a separate console for the guest log.

* `vioserial` sends binary data through port 0 of a virtio console. The test
  includes a slow reader, a 64 KiB full-duplex exchange, a drain timeout with
  interrupts masked, client unbind and rebind, and driver shutdown. The device
  of this boot has one port. The `vioserial-ports` group has several. There are
  no physical line settings. A completed write means the device returned the
  buffer. The host checks the actual bytes separately.
* `uart` uses QEMU's single-port `pci-serial` card and the profile in
  `drivers/udi_uart16550/pci.txt`. A second, two-port card must stay unbound.
  The `uart16550-multi` group drives such cards. The guest verifies line
  settings in the registers, rounding within the supported range, refusal above
  the maximum baud rate, modem signals, flow control, break, overrun accounting,
  timer polling with interrupts masked, and shutdown with transfers pending.

To test error detection, set `MK_SERIAL_FAULT` to `tx-corrupt`,
`rx-corrupt` or `rx-drop` when running either group directly. For example,
after building, `MK_SERIAL_FAULT=rx-drop sh host/minikernel/run-qemu.sh uart`
should fail with a byte mismatch.

## PC input and clock

Run `make check-pc` on x86-64. The guest checks keyboard and mouse
events sent over QMP, including signed motion and interrupts on the
two PS/2 ports. It reads a known starting time from the emulated CMOS
clock, checks that time advances, sets the clock across leap day and
tests a polled alarm. The guest compares the clock against the PIIX4
power-management timer. The host checks reported times through QMP.
Changes are confined to this guest. IRQ 8 is untested.

## Display

Run `make check-display`. The launcher removes
the default VGA device and selects the display by its QEMU device ID.
For each frame the host captures the screen over QMP and compares every
pixel with an independently generated pattern. The guest waits for a
key event before continuing. One frame changes a single bit in one
pixel. The host checks both the change and its repair.

* `bochs` checks six frames at 640×480, 800×600 and 1024×768. It tests
  XRGB8888, RGB565, direct framebuffer access and page flipping.
* `viogpu` checks five frames through the virtio GPU 2D command queue.
  It uploads rectangles, rejects invalid ones, disables the display
  and restores the frame. The driver supports one 640×480 XRGB8888
  output. There is no 3D acceleration or cursor support.

## HD Audio

Run `make check-hda`. The guest plays four stereo 16-bit PCM test signals
through an emulated Intel controller and output codec. It checks buffer
ordering, interrupts, stream position, invalid requests and closure with buffers
queued. The host checks QEMU's WAV output for the expected samples at 48 kHz,
mute, a 37 dB attenuation on the left channel and resampling from 44.1 kHz. No
host sound device is opened. The `hda-codecs` group tests capture. Jack events
are untested.

The default model is `intel-hda` (ICH6). Use
`MK_HDA_MODEL=ich9-intel-hda make check-hda` to test ICH9. This boot uses
QEMU instruction counting (`-icount shift=3,sleep=off`) so a pause on the
host cannot drain the audio buffers while the guest is stopped. On AArch64
the idle loop waits for interrupts with `yield` during this boot because
QEMU 8.2 can stall at `wfi` with that clock setting.

## USB hot-plug

Run `make check-usb`. Its general boots are the four for hot-plug and the two
for USB Ethernet. For hot-plug, the launcher uses QEMU's control protocol (QMP)
to send input when the guest is ready. The guest verifies a disk read, a key
press, mouse movement and a click. After unplugging all three devices it checks
that the input mapper saw both removals and that the old disk rejects reads. The
launcher attaches a different disk and new input devices to the same ports and
repeats the test with another key and reversed motion.

The guest checks that the disk mapper refuses writes. QEMU opens both USB
images read-only and the launcher compares them byte for byte after exit.

## USB Ethernet

Run `make check-usbnet`. Both boots use
QEMU's `usb-net` behind NEC xHCI. The default kernel selects CDC-ECM.
The `mk-rndis` kernel selects RNDIS through the USB bus driver's
`USBD_RNDIS_FIRST` option. The launcher checks the protocol, driver
bindings and MAC address. The guest exchanges ARP and ICMP traffic
with the emulated gateway, checks nine frame lengths from 63 to 1,514
bytes without retries and runs two rounds of 100 echoes by default.
These boots do not test NCM, link notifications or Ethernet hot-plug.

## AArch64 on QEMU virt

Run `make check-arm64` with `aarch64-linux-gnu-gcc`, the matching binutils
and `qemu-system-aarch64`. On Ubuntu these come from
`gcc-aarch64-linux-gnu`, `binutils-aarch64-linux-gnu` and `qemu-system-arm`.
Use `CROSS_COMPILE` to change the tool prefix. Logs are under
`build/minikernel-arm64/run-<group>/boot.log`.

```sh
make kernel-arm64
MK_ARCH=arm64 sh host/minikernel/run-qemu.sh all
```

This example runs the disk and network boot alone. It checks interrupts on
all four PCI lines. The launcher selects one Cortex-A57, 256 MiB of RAM
and `virt,gic-version=2,highmem=off`. The ELF kernel starts at EL1, sets
up an identity map and uses the PL011 console and virtual timer.
The PCI host uses ECAM and a memory-mapped port window. GICv2 routes
PCI interrupts 35–38 to logical lines 8–11. The guest prints `MK EXIT: 0`
on success before PSCI power-off. The launcher checks that line because
PSCI carries no exit code.

The port assumes this fixed layout and coherent DMA. It has no firmware
dependency. Only groups that ask for devices of the board use QEMU's device
tree (`host/minikernel/groups/README.md`). It covers the emulated board
only. The 32-bit ARM compile check is a separate target.

## RV64 on QEMU virt

Run `make check-rv64` with `riscv64-unknown-elf-gcc`, the matching binutils
and `qemu-system-riscv64`. Set `CROSS_COMPILE` to change the tool prefix.
After the build, `MK_ARCH=rv64 sh host/minikernel/run-qemu.sh virtio`
runs just the virtio pair. Use the same syntax for the other groups except
`pc` and `ata`, which require the x86-64 PC.
Logs are under `build/minikernel-rv64/run-<group>/boot.log`.

The RV64 boot path expects QEMU's fixed `virt` layout, one hart, 256 MiB
and `-bios none`. It uses machine mode, the 10 MHz timer, an NS16550 UART
and a PLIC. The kernel assigns root-bus PCI BARs through ECAM and maps the
four PCI interrupt inputs to logical lines 8–11. It uses no supervisor
firmware, and the device tree only for groups that ask for devices of the
board. Support is limited to this emulated board.
The x86-64 guest uses multiboot, firmware-assigned BARs and the PC PIC.

## Where to start reading

* `host/minikernel/kernel/` contains the boot code, memory allocator,
  console, interrupts and PCI enumeration. Start with `test.c` for test
  selection and USB Ethernet. Individual device groups have their own
  test files, including `display.c`, `vioscsi.c` and `pc.c`.
* `host/minikernel/groups/edu/` is the smallest complete test, with its
  driver in `drivers/udi_edu/`.
* `host/minikernel/run_qmp.py` drives input and USB device changes over QMP.
* `host/minikernel/osdep/` supplies host services to the common UDI runtime.
* `host/minikernel/mapper/` exposes the class interfaces to the tests.
  The shared SCSI disk implementation is in `udiref-2001-09-30/mapper/common/disk/`.
* `tools/gen_sprops.py` builds the static module table from driver properties.
* `udiref-2001-09-30/` contains the reference code, headers and interface libraries.
  See its original notice in `tools/copyrights/msgs/udi_reference` under that directory.
* `drivers/` contains the unmodified driver sources and supporting code.
  Individual source notices and provenance files remain in place.

## Licensing

The source root contains `LICENSE` for UDI-X's own code and `THIRD_PARTY.md`
for the reference implementation, imported material and the few files under
other terms.
Preserve the notices in the files you use.
