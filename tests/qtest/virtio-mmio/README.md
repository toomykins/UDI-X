# virtio-mmio

The virtio drivers in virtio-MMIO slots of boards that the
[minikernel](../../../host/minikernel/groups/virtio-mmio-io/README.md) does not
run on.

| Cases | Board | Register layout | CPU |
|---|---|---|---|
| `microvm-*`, `microvm-legacy-*` | x86-64 `microvm` | 2, and 1 | little-endian |
| `m68k-*` | m68k `virt` | 2 | big-endian |
| `or1k-*` | OpenRISC `virt` | 2 | big-endian |
| `vexpress-a9-*`, `vexpress-a9-legacy-*`, `vexpress-a15-legacy-*` | Arm Versatile Express | 2, and 1 | little-endian |
| `versal-*`, `versal-legacy-*` | AArch64 `xlnx-versal-virt` | 2, and 1 | little-endian |

    make check-qtest GROUP=virtio-mmio

Every board has these three cases:

* `storage`: `virtio-blk-device` and `virtio-scsi-device` read their whole images in
  pieces of 1 to 128 sectors. A sector that QEMU cannot read and one past the end
  are errors, and the disks work afterwards. A write reaches the block image. The
  SCSI driver refuses it. `virtio-rng-device` fills a buffer twice and does not
  write past it. `virtio-net-device` exchanges frames of 60 to 1514 bytes, bursts
  and a flood, and is unbound with frames under way.
* `console`: 20000 bytes each way through `virtio-serial-device`. A picture and two
  rectangles on `virtio-gpu-device` are compared with a screendump. A bad format
  and a bad rectangle are refused. The serial driver is unbound with requests
  waiting.
* `input`: keys, motion and positions from `virtio-keyboard-device`,
  `virtio-mouse-device` and `virtio-tablet-device`, and none after the unbind.

`microvm`, `microvm-legacy` and `m68k` also have `more`: `virtio-balloon-device`
takes 60 pages, `virtio-crypto-device` encrypts a vector of NIST SP 800-38A, and
a file is read from `virtio-9p-device`. Each refuses a bad request.

`microvm` and `microvm-legacy` have `refused`, about slots that a driver must leave
alone: an empty one, one with another device than the bus announced, and one where
the magic number, the version or the device type is wrong or the registers are too
few. The driver does not write to its status register. If the reset does not end,
if a queue, an interrupt or `VIRTIO_F_VERSION_1` is missing, or if the device does
not accept the features, the driver sets FAILED, resets it and keeps nothing. Then
the same slot binds and works. A device that disappears ends the request.

In all cases the interrupts are counted, and the status registers are 0 after the
unbind. `make check-qtest-faults GROUP=virtio-mmio` changes a bit on a disk, on the
wire, in a file, in the picture or in the expected motion, withholds the
interrupts, or leaves out what `refused` breaks. Each run must fail. Without interrupts `storage` does not get that
far: the block driver has no timer to fall back to and waits in its bind.

What this does not show:

* The host is a little-endian PC. The big-endian boards test byte order on the bus
  and in the rings, not a driver compiled for such a CPU. QEMU gives them layout 2
  whatever `force-legacy` says. A big-endian board with layout 1 would need other
  rings, which the drivers do not have.
* The inputs of the OpenRISC CPU cannot be intercepted. There the interrupt is the
  slot's InterruptStatus register, not the line.
* The LoongArch and SH-4 boards of QEMU 8.2.2 have no virtio-MMIO slots.
* The network driver does not ask for a filter, so it passes frames for other
  stations.
