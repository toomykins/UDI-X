# xilinx-soft

Xilinx' peripherals for FPGAs on QEMU's `petalogix-s3adsp1800`, `petalogix-ml605` and
`virtex-ml507`. Their registers have the byte order of the CPU: `qemu-system-microblaze` and
`-ppc` are big-endian, `-microblazeel` is little-endian.

    make check-qtest GROUP=xilinx-soft

The setup enables the board's interrupt controller. The UART and the Ethernet Lite MAC send
pulses. The test takes them from that controller and acknowledges them, as an operating
system would.

## UART Lite

[`udi_uartlite`](../../../drivers/udi_uartlite/PROVENANCE.md) on `petalogix-s3adsp1800` in both byte
orders. The test holds the other end of the line.

* 1 to 4096 bytes pass each way and are compared at the far end. The driver's
  counters agree. Interrupts arrive, and nothing waits for the driver's 20 ms poll.
* A client that does not read loses nothing. With XON/XOFF the driver stops the far end,
  and the far end the driver. DRAIN times out while the output is stopped.
* Impossible line settings and requests are refused. A rate 1% off is accepted and the
  real one is reported.
* Framing errors, parity errors and overruns, which are injected, are reported and counted.
* With a transmitter that stays full, FLUSH ends what waits, and unbind returns every
  request. FLUSH also empties the receiver.
* An interrupt of another device is not claimed. Registers that read as all ones mean that
  the device is gone.
* `uart-polled` has no interrupt. `uart-choice` offers descriptions with the wrong byte
  order, no rate, too few registers or 7 data bits.

The model has no baud rate, no line errors, and its transmitter always has room.

## Timer

[`udi_xps_timer`](../../../drivers/udi_xps_timer/PROVENANCE.md), both timers of all three boards,
on `petalogix-*` in both byte orders. Times are compared with QEMU's virtual clock.

* Single and repeated periods from 10 us up expire when they should, and as often. The load
  register has the right count. READ gives the time within a period, also between an
  expiry and its interrupt.
* A new START replaces an old period, and an expiry of the old one does not count. STOP stops.
* Impossible requests are refused and change nothing.
* Both timers run at once. Unbinding with requests under way answers each one and stops what
  runs, also what firmware had left on.
* `timer-long` has periods of 0.2, 4 and 40 s. The longest possible one, 69 s, is not waited for.
* `timer-choice`: a missing clock, interrupt or register, the wrong byte order and dead
  registers are refused. A core with one timer and one with 16-bit counters are recognised.
  The latter is injected.

The model starts a repeated period again when its interrupt is cleared, which hardware does
not. So periods are longer by the latency of the interrupt, and the test allows for that.

## SPI

[`udi_xilinx_spi`](../../../drivers/udi_xilinx_spi/PROVENANCE.md) on `petalogix-ml605` with its N25Q128
flash chips at four chip selects. The test speaks their protocol.

* `spi-be`, `spi-le`: the JEDEC ID, reads of 1 to 65531 bytes, words of 16 and 32 bits, a
  sector erased and a page programmed. The images are compared afterwards: nothing else has
  changed. A second client waits while the first one holds the bus.
* `spi-polled` has no interrupt.
* `spi-refused`: bad requests reach no chip. The levels of the select lines are checked.
* `spi-errors`: lost and late interrupts, a mode fault, a FIFO that does not empty and a core that
  is gone. The next transfer works.
* `spi-probe`: a wrong byte order, dead registers, and FIFOs of 16 bytes or none.
* `spi-unbind`: with requests in the queue, at many points of a transfer.

The model has no clock, and it ignores the mode, the loop and the master bit. The errors
and other FIFO sizes are injected.

## Ethernet Lite

[`udi_emaclite`](../../../drivers/udi_emaclite/PROVENANCE.md) on `petalogix-s3adsp1800` in both byte orders. The
test is at the other end of the wire.

* `lite-be`, `lite-le`: frames of all sizes are compared byte by byte in both directions,
  interrupts and counters are checked, the receiver is flooded, and the driver unbinds with frames
  waiting. The core does not tell the length of a frame, so IPv4, IPv6, ARP, 802.3 and other
  types are sent with and without a VLAN tag and a checksum.
* `lite-pairs-*`: a core with two buffers each way. Frames keep their order.
* `lite-requests`: another station address, reset, disable, enable, requests that the core
  cannot serve, and unbinding during an enable and a reset.
* `lite-errors`: a transmitter that hangs, lost interrupts, a status of all ones, an interrupt
  of another device.
* `lite-busy`, `lite-busy-pairs`: a transmitter that is never idle when the driver looks is not
  taken for one that hangs. The test holds back the end of each frame.
* `lite-link`, `lite-refused`: what a PHY may say, and registers that are not those of this core.

The model adds no checksum to a received frame, which hardware does, so the test sends one. It
has no PHY, and it never fills its second receive buffer. The test plays both parts.
In a flood the model drops frames while the only buffer is full.

## AXI Ethernet with AXI DMA

[`udi_axienet`](../../../drivers/udi_axienet/PROVENANCE.md) on `petalogix-ml605`, little-endian only: in the
big-endian machine the two devices have different byte orders, which hardware cannot have. The
driver uses both QEMU devices, `xlnx.axi-ethernet` and `xlnx.axi-dma`, for every frame.

* `axi-run`: as `lite-be`, and a tagged frame of 1518 bytes.
* `axi-filter`: four groups, a fifth, all groups, promiscuous mode, another station address, requests
  that make no sense, reset, disable and enable.
* `axi-link`: what the PHY says is injected. The speed of the MAC follows, half duplex counts
  as no link, and a frame waits until the link is back. `axi-gigabit`: the test adds the
  registers for 1000 Mbit/s to the model's PHY.
* `axi-damage`: receive descriptors with wrong lengths, flags and errors, and frames of 1519 to
  4000 bytes.
* `axi-recovery`: the engine is sent to descriptors where there is no memory, and halts. The error
  interrupt, a transmitter that stands still, lost interrupts, a shared line, an overrun and
  a reset that takes too long.
* `axi-refused`: no DMA engine, interrupt, PHY or station address, another device, and hardware
  that does not reset. The driver binds again afterwards.

The models take frames of any length, never overrun, and QEMU 8.2.2 sends no interrupt for a
DMA error. The error interrupt and the overrun are injected. Speed has no effect. The MAC's own
interrupt is not used, and a frame in the MAC survives a reset of the engine, unlike in hardware.

## Faults

`make check-qtest-faults GROUP=xilinx-soft` drops the interrupts of each driver, changes a bit on
the line, the wire or the flash image, starts a timer with another period or again after STOP, asks
for another group, leaves a damaged descriptor intact, and never ends a frame. Each run must fail.
