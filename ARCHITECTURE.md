# How UDI-X runs a driver

The [minikernel](host/minikernel/README.md) is a small operating system that
hosts UDI on x86-64, RV64 and AArch64. All of its devices are QEMU's models,
or software in the case of the RAM disk. The [qtest host](#run-a-driver-without-a-guest-cpu)
runs drivers for other boards, without a guest CPU. Neither shows how a
driver behaves on real hardware.

Start with a disk read to see where the operating system ends and the
driver begins.

## Trace a disk read

```text
Guest test                     smap_read(unit, ...)
                                       |
SCSI disk mapper              udi_scsi request
                                /             \
Host adapter driver        udi_vioblk        udi_ahci
                                |               |
Transport                  virtqueue       SATA commands
                                |               |
Emulated hardware          virtio-blk       ICH9 AHCI
```

1. The [guest test](host/minikernel/kernel/test.c) calls `smap_read` with
   a unit number, a logical block address and a destination buffer.
2. The [disk mapper](udiref-2001-09-30/mapper/common/disk/smap_disk.c)
   builds a SCSI request and submits it on the channel for that unit.
   Its [minikernel adapter](host/minikernel/mapper/scsimap_mk.c) polls
   the runtime while the caller waits.
3. [Virtio block](drivers/udi_vioblk/vioblk.c) translates the request
   into a virtqueue operation. [AHCI](drivers/udi_ahci/ahci.c) uses the
   shared [SCSI-to-ATA translation code](drivers/common/sat/sat.c) to
   issue a SATA command. Both drivers use UDI services to reach the bus.
4. The host dispatches interrupt work and scheduled callbacks. The driver
   completes the request, the mapper returns to its caller, and the test
   compares the data with the expected sector pattern.

The [NVMe driver](drivers/udi_nvme/) exposes each namespace as a SCSI
device to the same mapper. The [NVMe test](host/minikernel/kernel/nvme.c)
reads both namespaces with writes disabled. The mapper checks bounds
and rejects writes before either request can reach the controller.

The write tests use disposable images. The [launcher](host/minikernel/run-qemu.sh)
runs [a second check](host/minikernel/disk_image.py) outside the guest
to detect changes outside the expected sectors. Never attach a real disk
to this test kernel.

## Follow a partition read

The [partition test](host/minikernel/kernel/partitions.c) uses
`mk_block_read` to read a whole disk or a partition. The
[block client](host/minikernel/mapper/blkmap_mk.c) submits a
`udi_x_blk` request. [udi_blkpart](drivers/udi_blkpart/) checks the
range and translates the partition offset to a disk block number.
[udi_sd](drivers/udi_sd/) then issues a SCSI request to virtio block.

Both `scsimap` and `udi_sd` match SCSI disks. The
[module loader](host/minikernel/osdep/mk_osdep.c) selects `udi_sd` when
it sees the two virtio disks used for the partition boots. It installs
`scsimap` on the other general boots. A drop-in group makes its own
choice. This belongs to the test host.

The [SD test](host/minikernel/kernel/sdcard.c) uses the same block client
and `udi_blkpart` on two unpartitioned cards. [udi_sdmmc](drivers/udi_sdmmc/)
translates block requests to `udi_x_mmc` commands for the
[PCI SDHCI controller](drivers/udi_sdhci/).

## Read through a virtio SCSI adapter

The [virtio SCSI driver](drivers/udi_vioscsi/) uses request queue 2 of
the [shared transport](drivers/virtio/) to send SCSI commands. It checks
the response length and subtracts the residual from the requested byte
count before returning data. The [test](host/minikernel/kernel/vioscsi.c)
uses an INQUIRY with a short allocation length to check the count. It
also starts a read just before unbinding the driver. The adapter waits
for the device to return the buffers before releasing them.

## Read an optical disc

On x86-64, `-append mk=ata` selects the built-in PIIX3 IDE controller.
The [host](host/minikernel/osdep/mk_physio.c) maps legacy command and
control ports and delivers IRQs 14 and 15 to the same driver attachment.
[udi_ata](drivers/udi_ata/) uses the shared SCSI-to-ATA translation code
for disks and sends packet commands to optical drives. The
[CD mapper manifest](host/minikernel/mapper/scsi_cd.txt) binds the SCSI
mapper to device type 5 in this boot. The [test](host/minikernel/kernel/ata.c)
checks both a loaded and an empty drive.

## Check display and sound output

The [display client](host/minikernel/mapper/displaymap_mk.c) requests
a mode and submits pixels through `udi_x_display`. The Bochs driver
can also map its framebuffer. Virtio GPU keeps a copy in guest DMA
pages and transfers rectangles to a host resource. The
[launcher](host/minikernel/run_display.py) compares the resulting
scanout with a pattern it generates separately.

The [audio client](host/minikernel/mapper/audiomap_mk.c) submits
stereo PCM buffers through `udi_x_audio`. The guest checks completions
and the host [checks the WAV file](host/minikernel/hda_wave.py).

## Transfer serial data

The [serial client](host/minikernel/mapper/serialmap_mk.c) uses
`udi_x_serial` to talk to a [virtio console](drivers/udi_vioserial/)
or a [PCI UART](drivers/udi_uart16550/pci.txt). The
[launcher](host/minikernel/run_serial.py) exchanges data with the device
over a local socket. A separate serial port carries the guest test log.

## Use legacy PC ports

In the `pc` boot the [host](host/minikernel/kernel/pci.c) supplies
fixed I/O ranges for the i8042 controller and the CMOS clock. The
keyboard and mouse share the input mapper and use separate interrupt
lines. The [clock client](host/minikernel/mapper/rtcmap_mk.c) reads
and sets the time through the RTC interface.

## Send a packet

Network I/O follows a similar path. The [network mapper](host/minikernel/mapper/netmap_mk.c)
connects the kernel's packet interface to `udi_nic`. The virtio network and
Intel e1000 drivers transmit ARP requests and ICMP echoes through separate
QEMU user networks.

For USB Ethernet, [udi_cdce](drivers/udi_cdce/) uses the same network
mapper and sends frames through the USB bus and NEC xHCI. QEMU exposes
two configurations on one device. The [build](host/minikernel/build.sh)
links a second kernel with `USBD_RNDIS_FIRST` enabled in `udi_usbd`.
Every other object is shared. The launcher checks the selected protocol
and MAC address for each boot.

## Follow a USB device

Each USB boot starts with one PCI controller. The xHCI, EHCI, UHCI or OHCI
driver provides `udi_usbhc` to [the USB bus driver](drivers/udi_usbd/).
The bus driver enumerates devices and exposes their interfaces through
`udi_usbdi`. A USB disk binds to `udi_umass`, which accepts SCSI requests
from the same disk mapper used for virtio and AHCI. A keyboard or mouse
binds to `udi_uhid`. Its decoded events reach the guest through the
[input mapper](host/minikernel/mapper/inputmap_mk.c).

The [QMP launcher](host/minikernel/run_qmp.py) waits for serial messages
from the [guest test](host/minikernel/kernel/usb.c) before sending input
or changing devices. The guest checks the input reports and the loss of
the old disk before the launcher connects the replacements. The UHCI
configuration also exercises enumeration through a hub.

## Trace virtio input and RNG requests

The [virtio input driver](drivers/udi_vioinput/) shares the input mapper
with USB HID. The [guest](host/minikernel/kernel/input.c) checks device IDs,
usage pages, values and flags so it can distinguish relative mouse motion
from absolute tablet position. The QMP launcher supplies the events.

The [virtio RNG driver](drivers/udi_viorng/) provides the UDI 1.01
`udi_gio` interface. The [GIO client](host/minikernel/mapper/rngmap_mk.c)
queues a request in the client region and returns the completion status
and buffer contents to the [guest test](host/minikernel/kernel/rng.c).
A read larger than a page requires multiple virtqueue transfers.

## Reach a chip behind another driver

A sensor on an I²C bus has a driver of its own. Three drivers are stacked:

```text
Client                        udi_gio, gio_type "hwmon"
                                       |
Sensor driver                 udi_hwmon_i2c
                                       |  gio_type "i2c_slave"
Bus driver                    udi_i2cbus
                                       |  gio_type "i2c"
Controller driver             udi_aspeed_i2c, udi_i801 and others
                                       |
Emulated hardware             I²C controller and sensor
```

[udi_i2cbus](drivers/udi_i2cbus/PROVENANCE.md) offers one child for each chip that the
board's attributes list, and lets the chips take turns on the bus. The sensor
driver does not know which controller it is on. SPI works in a similar way, but the
controller itself has a child for each chip select, so
[udi_spinor](drivers/udi_spinor/PROVENANCE.md) binds to it directly.

These channels use `udi_gio` with operations that this project made up. The
[catalogue](META_CATALOGUE.md#part-4-conventions-for-udi_gio) lists the
headers. They are drafts and not part of the UDI specifications.

## What connects the layers

| UDI term | Role in this tree |
|---|---|
| Environment | The runtime that loads modules, binds devices and schedules callbacks. The [common implementation](udiref-2001-09-30/env/common/) calls the host for services such as memory, time and interrupts. |
| Metalanguage | The operations and data layouts shared by both ends of a channel. For example, `udi_scsi` defines the requests that the storage drivers accept. |
| Channel | A connection between two endpoints. A binding establishes which operations each endpoint implements. |
| Control block | The state carried by an operation. The interface defines who owns it and which completion returns it. |
| Region | The unit in which the environment serializes a driver's callbacks. An asynchronous request may finish after the initiating callback returns. |
| Mapper | An adapter between an OS-facing interface and a UDI class, such as a kernel block API and `udi_scsi`. |

The project targets UDI 1.01. The [draft catalogue](META_CATALOGUE.md)
covers the additional interfaces in this tree, which are not part of the
specifications. A driver that requires one
of those interfaces needs a matching provider or client on the host.

## From a manifest to a bound device

A driver's `udiprops.txt` lists its source files, dependencies, operations
and matching rules. For example, the [AHCI manifest](drivers/udi_ahci/udiprops.txt)
matches PCI storage controllers by class. A match selects a candidate.
The driver must still validate the resources it receives at bind time.

The [build script](host/minikernel/build.sh) compiles the chosen drivers
and invokes [gen_sprops.py](tools/gen_sprops.py) to generate a static
module table. The image contains the environment, interface libraries,
bridge, class mappers and drivers. Adding a package to `drivers/` alone
does not link it into this image. A
[drop-in test group](host/minikernel/groups/README.md) does, for the boots
of that group.

At boot, [kmain](host/minikernel/kernel/main.c) initializes memory, interrupts
and PCI before calling [mk_udi_start](host/minikernel/osdep/mk_osdep.c).
The runtime installs the modules. The PCI bridge enumerates children,
and the management agent matches the reported attributes against the
loaded drivers. The serial log records the bindings.

Not every device is on PCI. A drop-in group can declare PC devices at fixed
addresses, which the bridge presents with the attributes of a PCI function.
On the RV64 and AArch64 boards it can ask for devices in QEMU's device tree.
The [platform bus](host/minikernel/osdep/mk_platform.c) enumerates those with the
attributes of [udi_x_platform.h](udiref-2001-09-30/meta/platform/udi_x_platform.h).

## Boot the AArch64 guest

The [startup code](host/minikernel/kernel/arm64/boot.S) sets up the EL1
stack, exception table and memory attributes. It maps the first GiB as
device memory and the next 256 MiB as normal, cacheable RAM. The kernel
and DMA buffers use identical virtual, physical and bus addresses.

Both `virt` guests share [PCI configuration and BAR allocation](host/minikernel/kernel/virt_pci.c).
The [Arm board constants](host/minikernel/kernel/arm64/virt.h) keep PCI
memory BARs below the port window at `0x3eff0000`. The
[interrupt handler](host/minikernel/kernel/arm64/intr.c) masks a level
interrupt at the GIC distributor before completing it. The main loop
dispatches the UDI handler and re-enables the line once the device has
been serviced. Timer ticks follow the virtual counter so delayed interrupt
delivery does not stop elapsed time from advancing.

## Run a driver without a guest CPU

Most boards that QEMU emulates have no guest kernel here. The
[qtest host](host/qtest/README.md) runs the environment, the drivers and the test in
one Linux process instead. QEMU runs beside it with the board's devices, but
its CPU never executes an instruction.

1. A [board description](host/qtest/boards/) lists registers, interrupts and
   attributes as a device tree would. The host enumerates them on a platform
   bus. It can also scan the PCI bus of several host bridges.
2. A register access of the driver becomes a message to QEMU's
   [qtest protocol](host/qtest/osdep/qemu.c). The guest's RAM is shared memory, so the
   device's DMA reaches the driver's buffers.
3. QEMU reports the interrupt lines, and the host calls the handlers.
4. When nothing is left to do, the host [moves QEMU's clock](host/qtest/osdep/osdep.c)
   to the next timer.

The driver is compiled for the little-endian 64-bit PC, whatever the board is.
This tests the driver against the model of the device. It does not test it on
that board's CPU, with its caches or its firmware.

## Porting to a host

Start with the [public headers](udiref-2001-09-30/pub_include/) and one
device. The minikernel provides an example of each host responsibility.

| Responsibility | Implementation to read |
|---|---|
| Initialization, allocation, timers and scheduling | [mk_osdep.c](host/minikernel/osdep/mk_osdep.c). The poll loop runs deferred allocations, regions, timers and interrupt work. |
| Device I/O, DMA and interrupt dispatch | [mk_physio.c](host/minikernel/osdep/mk_physio.c). Review its address and coherency assumptions before adapting it. |
| Bus discovery and resource assignment | [x86-64 PCI](host/minikernel/kernel/pci.c) and [virt PCI](host/minikernel/kernel/virt_pci.c). The PC uses firmware-assigned BARs. RV64 and AArch64 assign their own. [virt_dt.c](host/minikernel/kernel/virt_dt.c) reads the device tree. |
| Host class API | [SCSI](host/minikernel/mapper/scsimap_mk.c), [block](host/minikernel/mapper/blkmap_mk.c), [network](host/minikernel/mapper/netmap_mk.c), [input](host/minikernel/mapper/inputmap_mk.c) and [RNG](host/minikernel/mapper/rngmap_mk.c) adapters. |
| Selecting modules | The explicit source and property lists in [build.sh](host/minikernel/build.sh). |

The [Linux userspace host](udiref-2001-09-30/env/linux-vfio/) provides
a second example. Its [mock suite](tests/linux-vfio/run-mock.sh) replaces
the hardware with NIC models. The [qtest host](host/qtest/osdep/) is a third,
with platform devices of either byte order. The [Microkit host](host/microkit/README.md)
runs each driver in an isolated process on seL4, and gives the environment's blocking
waits [a stack of their own](host/microkit/osdep/loop.c). Its test stops a disk driver on
purpose and [starts it again](host/microkit/README.md#a-driver-that-crashes). This host is
experimental: it was tested only in QEMU with one CPU, and its isolation
[has gaps](host/microkit/README.md#what-they-do-not-show), as a wrong DMA address is not
contained and any of the processes can program the timer that all of them need.

To bring UDI-X to a small kernel of your own, begin with the [kit](host/kit/README.md). It
fills in the services above for a kernel without threads or interrupts, and each of its
defaults can be replaced alone.

A real board also needs ownership of clocks, reset, pins, memory ranges
and interrupts. Read the relevant [package notes](DRIVERS.md) before
binding a platform driver. A successful build alone provides no evidence
that the device is safe to operate.
