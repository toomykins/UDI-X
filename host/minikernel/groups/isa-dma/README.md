# isa-dma

ISA DMA through the PC's 8237 controllers, and a device with ISA memory. The
test driver `probe.c` serves this group only. What a real driver takes from
here is [`isadma`](../../../../drivers/common/isadma/isadma.h), the helper for
one DMA channel.

`make check-isa-dma` boots twice. The first boot has eight checks:

* The bridge's custom attributes give the floppy controller line 6 and
  channel 2, the Sound Blaster 16 line 5 and channels 1 and 5.
* Four DMA buffers of 40000 bytes are below 16 MiB, and none crosses a
  64 KiB boundary. Without the constraints two in a row would.
* The VGA text window at 0xB8000 is written and read through PIO, and the
  host sees the same bytes.
* A floppy cylinder arrives on the 8-bit channel 2. The guest compares it
  with the image, and the host finds it at the bus address in guest memory.
* 4608 bytes go to the floppy. The image has them afterwards, and nothing
  else in it has changed.
* 40000 bytes of samples go out on the 16-bit channel 5. They are in QEMU's
  recording, unchanged.
* Lengths that the devices cannot move are refused.
* The drivers are unbound while the card plays. The request returns, the
  channel is closed and the buffers are free again.

In the `wrongdma` boot the floppy controller is declared with channel 3. The
driver's timer ends the request, and the guest must report exactly that.

QEMU's devices differ from the hardware in two ways that a driver author will
meet. The sound card starts its channel over after a single block, so
`isadma_left()` gives the whole block instead of 0. And it plays a single
block of stereo samples for twice the programmed length.
