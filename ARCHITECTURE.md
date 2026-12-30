# How UDI-X runs a driver

The [minikernel](host/minikernel/README.md) is the smallest working host.
It discovers PCI devices and runs the same ten C drivers on x86-64 and
RV64 across four QEMU boots per target. Start with a disk read to see where the
operating system ends and the driver begins.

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

The write tests use disposable images. The [launcher](host/minikernel/run-qemu.sh)
runs [a second check](host/minikernel/disk_image.py) outside the guest
to detect changes outside the expected sectors. Never attach a real disk
to this test kernel.

Network I/O follows a similar path. The [network mapper](host/minikernel/mapper/netmap_mk.c)
connects the kernel's packet interface to `udi_nic`. The virtio network and
Intel e1000 drivers transmit ARP requests and ICMP echoes through separate
QEMU user networks.

## Follow a USB device

Each USB boot starts with one PCI controller. The xHCI, EHCI or UHCI
driver provides `udi_usbhc` to [the USB bus driver](drivers/udi_usbd/).
The bus driver enumerates devices and exposes their interfaces through
`udi_usbdi`. A USB disk binds to `udi_umass`, which accepts SCSI requests
from the same disk mapper used for virtio and AHCI. A keyboard or mouse
binds to `udi_uhid`. Its decoded events reach the guest through the
[input mapper](host/minikernel/mapper/inputmap_mk.c).

The [QMP launcher](host/minikernel/run_usb.py) waits for serial messages
from the [guest test](host/minikernel/kernel/usb.c) before sending input
or changing devices. The guest checks the input reports and the loss of
the old disk before the launcher connects the replacements. The UHCI
configuration also exercises enumeration through a hub.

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
covers the additional interfaces in this tree. A driver that requires one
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
does not link it into this image.

At boot, [kmain](host/minikernel/kernel/main.c) initializes memory, interrupts
and PCI before calling [mk_udi_start](host/minikernel/osdep/mk_osdep.c).
The runtime installs the modules. The PCI bridge enumerates children,
and the management agent matches the reported attributes against the
loaded drivers. The serial log records the bindings.

## Porting to a host

Start with the [public headers](udiref-2001-09-30/pub_include/) and one
device. The minikernel provides an example of each host responsibility.

| Responsibility | Implementation to read |
|---|---|
| Initialization, allocation, timers and scheduling | [mk_osdep.c](host/minikernel/osdep/mk_osdep.c). The poll loop runs deferred allocations, regions, timers and interrupt work. |
| Device I/O, DMA and interrupt dispatch | [mk_physio.c](host/minikernel/osdep/mk_physio.c). Review its address and coherency assumptions before adapting it. |
| Bus discovery and resource assignment | [x86-64 PCI](host/minikernel/kernel/pci.c) and [RV64 PCI](host/minikernel/kernel/rv64/pci.c). The two guests get BAR assignments differently. |
| Host class API | [Storage](host/minikernel/mapper/scsimap_mk.c), [network](host/minikernel/mapper/netmap_mk.c) and [input](host/minikernel/mapper/inputmap_mk.c) adapters. |
| Selecting modules | The explicit source and property lists in [build.sh](host/minikernel/build.sh). |

The [Linux userspace host](udiref-2001-09-30/env/linux-vfio/) provides
a second example. Its [mock suite](tests/linux-vfio/run-mock.sh) replaces
the hardware with NIC models. The minikernel and the Linux mock test
different driver sets.

A real board also needs ownership of clocks, reset, pins, memory ranges
and interrupts. Read the relevant [package notes](DRIVERS.md) before
binding a platform driver. A successful build alone provides no evidence
that the device is safe to operate.
