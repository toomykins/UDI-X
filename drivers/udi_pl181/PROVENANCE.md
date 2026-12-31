# udi_pl181 provenance

Original UDI-X code under BSD-3-Clause. No code was copied. It offers one SD/MMC
slot through the draft `udi_x_mmc` interface. `udi_sdmmc` drives the card.

Hardware facts come from:

* the *ARM PrimeCell Multimedia Card Interface (PL180) Technical Reference Manual*,
  ARM DDI 0172A: registers, state machines, flags, the pause between two writes
  to one register. The PL181 manual (DDI 0205) was not available
* Linux's `mmci.c`, `mmci.h` and device trees (GPL, read for facts only): the
  part number of the PL181, the versions of other designers and with other FIFOs,
  the order of steps for reads and writes, interrupts and clocks of the boards
* the behaviour of QEMU 8.2.2's `pl181` (its source in a later version was read
  for facts only)

The structure of the udi_x_mmc side follows `udi_sunxi_mmc` of this tree.

## Supported

`arm,pl180` and `arm,pl181` on the platform bus, with the clock rate of MCLK in
`plat_clock_frequency`. The ID registers must say ARM, part 0x180 or 0x181,
configuration 0. The versions of ST and Qualcomm and ARM's versions with a deeper
FIFO are refused: they have other registers and flags. The Versatile Express
boards that Linux drives as such a version are therefore not covered, only
QEMU's.

## Tested

QEMU 8.2.2, `-M versatilepb` (both controllers) and `-M vexpress-a9`, with SDSC and
SDHC cards, in the qtest host. See [`pl181`](../../tests/qtest/pl181/README.md) and
[`pl181-slot`](../../tests/qtest/pl181-slot/README.md), also for what the model leaves
out. Never tested on real hardware.

## Limits

* One data line. The controller has a 4-bit mode, but the platform bus does not
  say whether the board wires it.
* The card clock is at most MCLK / 2 and 25 MHz: 12 MHz on these boards. The
  controller cannot stop the clock when its FIFO of 64 bytes is full. At 12 MHz
  the driver then has 21 µs from the interrupt at half the FIFO to an overrun. After
  an overrun or underrun it halves the clock, down to 1 MHz, until the client sets
  it again.
* No card detect and no write protect: those are signals of the board. A slot
  always claims to hold a card, and a card that is changed is not noticed.
* Programmed I/O only, no DMA. Commands of up to 64 blocks.

* No high speed, 1.8 V, CMD23 or SDIO.
* The output voltage field of the power register stays 0. Its meaning depends on
  the board.
* The command line is always push-pull. The manual has an open-drain mode for
  finding several MMC cards on one bus.

## Not exercised

* Real bus timing, and with it whether the driver is fast enough.
* MMC cards. QEMU 8.2.2 has none for this controller.
* The wait for the end of the data after the last word of a write. QEMU reports
  it together with that word.
* The index of the command in a response is not compared. QEMU leaves the register
  at 0. A wrong CRC is noticed.
