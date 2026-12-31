# vmware-svga

QEMU's VMware SVGA II through
[`udi_vmsvga`](../../../../drivers/udi_vmsvga/PROVENANCE.md), on x86-64.
QEMU 8.2 has no such device for RISC-V and Arm.

`make check-vmware-svga` boots four times:

| Boot | Device |
|---|---|
| plain | 16 MiB and the VGA BIOS |
| `bare` | 2 MiB, no VGA BIOS, on q35 |
| `stalled` | as plain, but the guest stops the device from reading its FIFO |
| `tiny` | as plain, with 1 MiB |

The guest announces each drawing on the console. The host draws the same into
its own picture and compares every pixel with a screendump.

The plain boot checks:

* The driver reports the device, its memory and the modes that fit.
* The VGA text screen stays until a mode is set. Flushes are refused.
* A 1024x768 picture, single pixels, and four rectangles in one request. One
  pixel gets a wrong bit, and the host must find that pixel and no other.
* Bad modes, pitches, offsets, rectangles, buffers, connectors and control
  requests get the right status. The picture stays.
* Mode off is black.
* 1920x1080, in parts, and four rectangles drawn in the mapped framebuffer.
  `drive.py` reads the device's FIFO: the last command is the update of the
  last rectangle.
* Eight flushes at once end in order.
* Unbind right after a burst of flushes, with the driver's timer running,
  answers each request, frees the memory and leaves the picture.

In the `bare` boot QEMU shows a copy of the video memory that only UPDATE
commands change. It checks:

* 640x480 as the first mode, for which QEMU drops the first updates.
* A new drawing in the mapped framebuffer stays invisible. After a flush of
  two rectangles exactly these appear, and after a full flush the rest.
* 3776 flushes while nobody looks at the screen. The FIFO holds 3276, so the
  driver has to make room with SYNC. The host sees that the device has read
  commands, that whole commands wait, and that the picture is right.
* Modes that need more than 2 MiB are not offered.

The `stalled` boot checks:

* With a full FIFO and no progress a flush fails with `UDI_STAT_TIMEOUT`
  after 1000 attempts. The next modeset makes everything work again.
* Unbind while one flush waits for the FIFO and seven in the queue. All eight
  end with `UDI_STAT_TERMINATED`. Two more got `UDI_STAT_BUSY` before.

In the `tiny` boot no mode fits. The driver must refuse the device, and the VGA
text screen stays.

After an unbind the guest overwrites the free memory. A timer that the driver
left running then stops the kernel.

`client.c` is a `udi_x_display` client that keeps several requests in flight
and passes bad fields on. `draw.h` and `drive.py` hold the two copies of the
picture.

The device has no interrupts to check. In the plain boot QEMU shows the video
memory itself, so a screendump cannot tell whether an UPDATE was sent. The
look at the FIFO and the `bare` boot do that.
