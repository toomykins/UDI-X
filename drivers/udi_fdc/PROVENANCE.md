# udi_fdc provenance

Original UDI-X code under BSD-3-Clause. No code was copied.

Hardware facts come from:

* Intel, *82077AA CHMOS Single-Chip Floppy Disk Controller*, order number
  290166-007: registers, commands, status bits, timing
* the behaviour of QEMU's `fdc.c`, `fdc-isa.c` and `fdc-sysbus.c` (MIT
  licence, read for facts only)

The 8237 is programmed by [`drivers/common/isadma`](../common/isadma/isadma.h).
The interface is the `udi_x_blk` 0.91 draft.

One driver serves three attachments:

| Match | Registers | Data |
|---|---|---|
| ISA, PNP0700 | ports 0x3F0 to 0x3F5 (set 0) and 0x3F7 (set 1) | 8237 channel of `%isa_dma0`, or the FIFO if there is none |
| platform, `SUNW,fdtwo` | set 0, eight bytes | FIFO |
| platform, `intel,82077aa` | set 0, eight bytes | FIFO |

`SUNW,fdtwo` is the name of the node in the firmware of sun4m machines, as
Linux looks for it (`arch/sparc/include/asm/floppy_32.h`, GPL, read for this
name only). No
device tree binding for a plain memory-mapped 82077AA is known to us, so the
third string is this driver's own.

## Tested

QEMU 8.2.2, never real hardware:

* the PC's own `isa-fdc` with DMA and without, disks of 2.88, 1.44 and 1.2 MB
  and 720, 360, 320 and 180 KB: [group `fdc`](../../host/minikernel/groups/fdc/README.md)
* `sun-fdtwo` of the `SS-5` and `sysbus-fdc` of the `magnum`, by qtest without
  a guest CPU: [`fdc`](../../tests/qtest/fdc/README.md)

## Behaviour

* Drives 0 and 1 are looked for at bind: the head must move to cylinder 2 and
  find track 0 again. A drive can be empty.
* The driver looks at the disk change signal before every request and at
  `udi_x_blk_info_req`. It does not poll, so an idle client learns of a new
  disk when it asks. Each change gives a new generation and one
  `UDI_X_BLK_EV_CHANGED`. The signal is read again before each part of a
  request, up to a cylinder, and a change ends the request.
* The format is found by reading: the data rate at which sector headers
  appear, the highest sector number, and whether head 1 and cylinder 79 can be
  read. This takes about a second.
* The motor stops three seconds after the last request.
* A transfer that fails is tried three times, from track 0 again.
* There is no write cache. A write is answered when the controller is done.

## Limits

* MFM sectors of 512 bytes, 8 to 48 on a track, 40 or 80 cylinders. Extra
  cylinders are not used. A disk with 40 cylinders in a drive with 80 is
  shown without a usable format, as there is no double stepping.
* No formatting: `udi_x_blk` has no operation for it.
* Two drives of the four that the controller could have.
* Without DMA a write polls the FIFO for up to four sectors at a time, which
  takes some 50 ms of processor time on real hardware.
* After a write without DMA, QEMU accepts the data, writes it, and never gives
  the result. If that happens the driver resets the controller and compares
  the sectors with the data. A real controller reports "end of cylinder", and
  the driver takes that as success, as Intel's data sheet says.
* QEMU returns zeros instead of an error if an image cannot be read, so read
  errors of the medium are not tested. CRC errors, overruns and the time that
  the motor and the head need are not modelled either.
* The Sun's auxiliary I/O register, which has the terminal count and the eject
  motor, is not used.
* Controllers older than the 82077AA should work, as a refused CONFIGURE or
  PERPENDICULAR MODE is tolerated. Nobody has tried.
