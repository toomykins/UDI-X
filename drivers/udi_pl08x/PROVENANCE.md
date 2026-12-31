# udi_pl08x

A driver for Arm's PrimeCell DMA controllers PL080 (8 channels) and PL081 (2 channels), for
copies in memory, as a `udi_gio` provider with the operations in [`pl08x_gio.h`](pl08x_gio.h).

## Sources

The code is original. Its skeleton follows this project's `drivers/udi_sifive_pdma`. The
hardware facts come from

* the PrimeCell DMA Controller (PL080) Technical Reference Manual, ARM DDI 0196G,
* Linux 6.17's binding `arm-pl08x.yaml`, for the names and what a board can say, and
  `drivers/dma/amba-pl08x.c`, for the versions of other makers. Facts only,
* QEMU 9.2's `hw/dma/pl080.c`, `hw/arm/versatilepb.c`, `hw/arm/realview.c`,
  `hw/arm/mps2-tz.c` and `hw/misc/iotkit-secctl.c`, for what the models do. The tests ran on
  QEMU 8.2.2.

The PL081's own manual, DDI 0218, was not read. Its two channels and its part number come from
Linux and QEMU. No Linux or QEMU code was copied.

## What the platform has to provide

* Register set 0, 4 KiB with 32-bit accesses, and interrupt 0, the combined one (DMACINTR).
* Register set 1: the memory that clients may reach, below 4 GiB. The device tree has no
  such entry, so the board has to add it. Without it the driver does not bind: a client
  must not reach any address it likes.
* `pl08x_mem_ahb2`, a boolean, if only bus master 2 of a PL080 reaches that memory and the
  driver's own. It stands for a node with `mem-bus-interface-ahb2` and without
  `mem-bus-interface-ahb1`. A platform bus mapper would have to derive it. Such a
  controller gets no chains, so a part is a single item. Bit 0 of a link would select bus master 2
  for them, but QEMU takes it for a part of the address. A PL081 has one bus master and ignores
  the attribute.

The ID registers decide between PL080 and PL081, whatever the node says: Linux's
`versatile-ab.dts` names a PL081 where QEMU's board has a PL080. Versions of other makers, such as Samsung's PL080S and
Faraday's FTDMAC020, have other registers and are refused by their ID. So is a
controller with a channel in use.

## Behaviour

* A request has a channel of its own, from the last one down. Those have the lowest
  priority, and Arm recommends channels 6 and 7 for copies in memory.
* It is cut into parts, one interrupt each: 3836 bytes from or to a client's buffer, which go
  through a page of the driver, and up to 16 chained items, or one, of 4092 words, halfwords or bytes
  for a copy inside the window.
* A part whose interrupt is lost ends within a quarter of a second. One without an end
  gets UDI_STAT_TIMEOUT a second after anything last ended on any channel, or after 10
  seconds, because channels with a higher priority can hold it up.
* A channel that is off without a reason has failed after two looks of the timer, a quarter of a
  second apart. Until then the reason may be in an event on its way from the interrupt's handler.
* A channel is stopped before its request is answered. If it does not stop, it is left alone
  until it does, up to three seconds into an unbind. Then its page of memory is given up.
* After each start the driver writes the controller's configuration again, with the same
  value. QEMU's model does a whole transfer in the write that starts it and only updates its
  interrupt lines on the next write to a register below 0x100. Without this no interrupt
  comes. It has no effect on hardware.

## Open questions

* A DMA engine is a service for other drivers more than a device of its own. UDI has no
  metalanguage for that, and `udi_x_platform.h` only a draft of its resources. These
  operations are private until there is one. The same question is open for `udi_sifive_pdma`,
  which has a child for each channel. Here the driver chooses the channel.

## Limits

* No transfers to or from peripherals, and no repeating ones.
* The window has to be coherent with the CPU's caches if the CPU uses it too. The driver
  synchronizes only its own pages.
* Suspend and resume are acknowledged and do nothing. The next request switches a controller on
  that lost its state.

## Public test

`make check-qtest GROUP=pl08x` runs this driver on QEMU's `versatilepb` (PL080), `realview-pb-a8`
and `mps2-an505` (PL081). See its [README](../../tests/qtest/pl08x/README.md). In the model a
transfer takes no time and has no bus errors, so the driver's handling of slow, failed and stuck
transfers was only seen with false register values. The public test has no unbind with a channel that
never stops and no failed allocation. Both were tried once, with a changed test and a changed driver:
the unbind ends after 3 seconds and gives up one page, and a bind that fails at the fourth channel or
at the interrupt leaves nothing behind.

The driver has not run on real hardware.
