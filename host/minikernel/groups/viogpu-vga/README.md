# viogpu-vga

QEMU's `virtio-vga`, a virtio GPU that is also a VGA, through
[`udi_viogpu`](../../../../drivers/udi_viogpu/PROVENANCE.md). It runs on
x86-64 and RV64. QEMU has no such device for AArch64. The older `viogpu` group
covers `virtio-gpu-pci` on all three.

`make check-viogpu-vga` boots four times. The plain boot checks:

* The driver finds the virtio structures behind the VGA registers in BAR 2,
  and offers one mode.
* A flush or DPMS without a mode is refused. The VGA side stays on the screen
  until a mode is set. On x86-64 that is the text screen of the VGA BIOS.
* A full picture, single pixels and four rectangles in one request, with
  interrupts. `scene.py` compares every pixel with a screendump. Twice one
  pixel gets a wrong bit, and the host must find that pixel and no other.
* Bad modes, flushes, flips and control requests get the right status. The
  picture stays.
* DPMS off and on, and mode off.
* Of seven flushes at once four are done in order and three are turned away.
* Unbind with four flushes outstanding: the one at the device ends, the others
  are terminated, the memory is free and the picture is gone.

`layout` does the same with the virtio structures at other offsets
(`page-per-vq`), a `hostmem` BAR, two outputs and no ROM, on q35 on x86-64.

In `nomem` the device has less memory than the picture needs. The modeset must
fail with `UDI_STAT_RESOURCE_UNAVAIL` twice, and the VGA screen stays.

In `silent` the guest disables INTx. The driver must give up after five
seconds, refuse the next request at once and still unbind.

The display client and the drawing code are in
[`bochs-vga`](../bochs-vga/README.md).
