# udi_bcm2835_dma

The DMA controller of the BCM2835, BCM2836 and BCM2837 (`brcm,bcm2835-dma`).

## Sources

The code is original. The hardware facts come from

* QEMU's `hw/dma/bcm2835_dma.c`,
* Linux 6.17's `drivers/dma/bcm2835-dma.c` and `bcm283x.dtsi`, for the bits that the model
  leaves out, how to stop a channel, the name, and the order of the interrupts.

The driver follows `udi_sifive_pdma`, another driver of this port, in how it moves a request
through a page of its own. No Linux or QEMU code was copied.

## Interface

A `udi_gio` child for each channel, with READ and WRITE on a window of bus addresses:
[`dma_gio.h`](dma_gio.h). The platform's node says what the driver may use:

| attribute | |
|---|---|
| `bcm2835_dma_channels` | a bit for each channel. The firmware uses some, and Linux gets the others as `brcm,dma-channel-mask` |
| `bcm2835_dma_window` | the bus address where the window starts, as the controller sees it |
| `bcm2835_dma_window_size` | its size in bytes |

These names are this driver's own. Without the first and the last it does not bind. The window
starts at 0 if there is no address.

Open question: UDI has no metalanguage for a DMA controller that serves other drivers. So
nothing connects a channel to the request line of a peripheral, which is what these channels are
mostly for.

## Behaviour

* Up to four of the channels 0 to 10 that have an interrupt. They work at the same time.
* A request goes in parts of 4032 bytes through a page that the driver owns. A control block at
  its end describes the part.
* Whole words only. The hardware can do bytes, but QEMU's model cannot, so nothing would test
  it.
* A part has ended when the end bit is set and no control block is left. The active bit does not
  count: after the interrupt it may stay set in a channel that is idle, as Linux's driver notes.
  QEMU's model clears it.
* A part that takes a second, an error on the bus and a client that leaves end in a reset of the
  channel. Without an end of that the channel is not used any more. Unbind resets it once more,
  and the page is given up if that fails too, rather than freed while the hardware may write to
  it.
* The driver does not touch the registers that all channels share, so whoever starts the machine
  must have enabled the channels, as the firmware does. The bind fails if one of the chosen
  channels is busy.

## Tests

`make check-qtest GROUP=bcm2835-soc` with QEMU 8.2.2: `raspi0` and `raspi2b`. See the
[test](../../tests/qtest/bcm2835-soc/README.md).

## Limits

* Never run on hardware.
* No request lines, no chains of control blocks and no two-dimensional transfers.
* Channels 11 to 15 are not used. The first four share an interrupt, and 15 is somewhere else.
* The lite channels 7 to 10 are treated as the others. A part is far below their limit of 64 KB.
* The BCM2711's channels with 40-bit addresses are others.
