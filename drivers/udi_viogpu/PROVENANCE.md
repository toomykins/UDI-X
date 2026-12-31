# udi_viogpu provenance

Original UDI-X code under BSD-3-Clause.

The configuration layout, 2D commands, response codes and pixel formats
follow [VIRTIO 1.2](https://docs.oasis-open.org/virtio/virtio/v1.2/virtio-v1.2.html)
section 5.7. The driver uses the shared virtio transport, the request queue
pattern of [udi_bochs_display](../udi_bochs_display/) and the teardown
order of [udi_vioinput](../udi_vioinput/). The mode uses the VESA DMT
640×480 timing at 60 Hz.

## Limitations

- Scanout 0 only, with one fixed 640x480 XRGB8888 mode.  The size the host
  asks for is ignored, and other scanouts are not touched.
- There is no mappable framebuffer. Clients send pixels with `flush_req`.  No page
  flips, cursor, EDID, blob resources, VirGL or other 3D.
- The shadow frame takes 300 DMA pages (1.2 MB) from bind to unbind.
- No events. The driver reads connector status on each `connector_req`.
- After a malformed response, or none within 5 seconds, requests fail until
  the driver is bound again.  It does not reset the device by itself.
- Suspend and resume are acknowledged but do nothing. A device that loses
  its state needs a rebind.
- Unbinding the driver resets the device, which blanks the display.
- `virtio-vga` is also a VGA.  The driver does not touch that side.  QEMU
  shows it until the first modeset.  When the driver has reset the device,
  QEMU 8.2.2 shows a notice instead of the VGA picture until the VGA side
  draws something new.

## Tested

QEMU 8.2.2:

- The `viogpu` group of `make check-display`: `virtio-gpu-pci` on x86-64,
  RV64 and AArch64.
- [`make check-viogpu-vga`](../../host/minikernel/groups/viogpu-vga/README.md):
  `virtio-vga` on x86-64 and RV64, also with `page-per-vq`, `hostmem` and
  two outputs, with a device that runs out of memory and with one whose
  interrupts are lost.  QEMU has no `virtio-vga` for AArch64.
- `virtio-gpu-device` on virtio-MMIO, register versions 1 and 2: the group
  [`virtio-mmio-io`](../../host/minikernel/groups/virtio-mmio-io/README.md) on RV64 and
  AArch64, and `make check-qtest GROUP=virtio-mmio` without a guest on other boards.
- Not tested: the GL and vhost-user variants, and blob resources.
