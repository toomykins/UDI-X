# udi_sifive_pdma provenance

Original code for this port (BSD-3-Clause): the platform DMA engine of SiFive's FU540
and FU740 and of Microchip's PolarFire SoC as a `udi_gio` provider with the operations in
[`pdma_gio.h`](pdma_gio.h). The skeleton follows this project's `drivers/udi_edu`.

## Sources

- SiFive, "FU540-C000 Manual" v1.0, chapter 12.
- Linux's binding `sifive,fu540-c000-pdma.yaml`, for the names, and
  `drivers/dma/sf-pdma/`, for one fact: the interrupt enable bits are 14 and 15. The
  manual has them at 26 and 27. No code was taken from Linux.
- QEMU's `hw/dma/sifive_pdma.c`, read for what the model leaves out. No code was taken
  from it.

## What the platform has to provide

- Register set 0, at least 0x3120 bytes, 32-bit accesses.
- Interrupts 0 to 7: the end and an error of channel 0, then the same of the others. This
  is the order of the device tree. The bridge mapper took only 4 interrupts per
  device before this driver.
- Register set 1: the memory that clients may reach, below 4 GiB of size. The device
  tree has no such entry. The board has to add it, for example with the L2 cache's memory
  or a flash window. Without it the driver does not bind: a client must not reach
  any address it likes.

## Behaviour

- A transfer goes through a page of the driver, because the engine cannot cancel one. It
  is cut into parts of up to 4096 bytes, one interrupt each.
- The manual asks for addresses that fit the size of the accesses. The driver uses the
  largest size that fits all of a part, up to 64 bytes.
- A transfer without an interrupt completes after a second. One that does not end
  blocks only its channel until it does.
- If a channel still runs three seconds into an unbind, its page of memory is given up.

## Open questions

- A DMA engine is a service for other drivers more than a device of its own. UDI has no
  metalanguage for that, and `udi_x_platform.h` only a draft of "DMA channels". These
  operations are private until there is one.

## Limits

- No repeating transfers and no copies from the window to itself.
- Page and window have to be coherent with the CPU's caches, as on these chips.

## Public test

`make check-qtest GROUP=sifive` runs this driver on QEMU's `sifive_u` and
`microchip-icicle-kit`. See its [README](../../tests/qtest/sifive/README.md). In the model a
transfer takes no time, so a real one never overlaps another.

The driver has not run on real hardware.
