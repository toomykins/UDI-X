# i8237

The PC's two DMA controllers through
[`udi_i8237`](../../../../drivers/udi_i8237/PROVENANCE.md). x86-64 only. Unlike in
[`isa-dma`](../isa-dma/README.md) and [`sb16`](../sb16/README.md), the driver owns the
controllers. The devices at the other end are the PC's floppy controller on
channel 2 and three Sound Blaster 16 on channels 1 and 5, 0 and 6, 3 and 7.
[`pcdma.h`](pcdma.h) works them by their ports.

`make check-i8237` boots three times. The first boot has nine checks in the
guest and three in `drive.py`:

* Seven channels have a buffer of 32 KiB each. Different data goes into all
  of them, partly over one another, and comes back.
* A cylinder of 18432 bytes comes from the disk, and a request that waited for the
  end is answered.
* A read that is shorter than the transfer leaves the right number of bytes. A wait
  times out, a second one is refused, and a stop ends the first.
* 4608 bytes go to the disk. The launcher compares the whole image. The end of this transfer is
  not lost although another channel's state is read first, which clears it in the
  hardware.
* A cyclic channel reports its end once and stays open.
* The three cards play 8000 bytes each at the same time, first 8-bit and then 16-bit
  samples. `wave.py` finds them unchanged in QEMU's recordings.
* 14 bad requests are refused, and a second start.
* The driver is unbound while the three cards play from cyclic channels and a wait is
  outstanding on each. `drive.py` reads the controllers' masks before, during and
  after.

The other boots:

* `words`: QEMU's floppy controller is on channel 5, which no PC has. Data from a
  device moves in 16-bit units, and the second controller has an end.
* `absent`: the first register set is where no device is. The driver does not bind.

These changes to the driver made it fail: a wrong page register, an unbind that
leaves the channel open or forgets a wait, a wait without its limit, and one that is
looked after only once.

QEMU differs from the hardware here:

* Its sound card starts over by itself, so the controller never sees an end. The test
  takes the card's own note of it.
* It takes 127 as the middle of 8-bit samples, so 255 overflows. `wave.py` expects
  that.
* The count of a cyclic channel is not loaded again after a floppy transfer.
* The floppy controller reports a normal end if it runs out of sectors.
