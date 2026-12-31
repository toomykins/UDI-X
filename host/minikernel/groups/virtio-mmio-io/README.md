# virtio-mmio-io

The virtio devices that [`virtio-mmio`](../virtio-mmio/README.md) leaves out, in
the `virtio,mmio` slots of the RV64 and AArch64 `virt` boards:

| QEMU | Driver |
|---|---|
| `virtio-scsi-device` with `scsi-hd` | [`udi_vioscsi`](../../../../drivers/udi_vioscsi/PROVENANCE.md) |
| `virtio-serial-device` with `virtserialport` | [`udi_vioserial`](../../../../drivers/udi_vioserial/PROVENANCE.md) |
| `virtio-gpu-device` | [`udi_viogpu`](../../../../drivers/udi_viogpu/PROVENANCE.md) |
| `virtio-keyboard-device`, `virtio-mouse-device`, `virtio-tablet-device` | [`udi_vioinput`](../../../../drivers/udi_vioinput/PROVENANCE.md) |

`make check-group-rv64 GROUP=virtio-mmio-io`, or with `-arm64`, boots three
times. The first boot has the legacy register layout, QEMU's default, and
`modern` has version 2. Both have fifteen checks:

* Each driver binds to its own devices, and all six run.
* All sectors of the disk but one hold their pattern, with interrupts. The one
  that QEMU cannot read, a read past the end and a write are refused with the
  right sense data. Then the disk still reads.
* 20000 bytes go each way through the port and are compared at both ends.
* `drive.py` presses two keys, moves the mouse and the tablet and presses a
  button of each. The guest gets exactly these events, each device its own,
  with an interrupt for each report.
* A picture, one wrong pixel, its repair and four rectangles in one request are
  compared with screendumps. A bad mode and bad flushes are refused.
* Unbind: a read of the throttled disk ends first. 32 requests that the port
  cannot send are terminated, and the host got what was acknowledged. Flushes
  of the display are terminated and the picture is gone. Input has no effect
  afterwards. The status register of every device is 0.

`corrupt` has one wrong bit on the disk. The guest must report that byte.

The drawing code and the display client are in [`bochs-vga`](../bochs-vga/README.md).
