# udi_zynqmp_dma provenance

Original code for this port (BSD-3-Clause): a channel of the general purpose DMA engines of
Xilinx' Zynq UltraScale+ MPSoC (GDMA and ADMA, 8 channels each) and Versal (ADMA, 8 channels)
as a `udi_gio` provider with the operations in [`zdma_gio.h`](zdma_gio.h). The skeleton follows
this project's `drivers/udi_sifive_pdma`.

## Sources

- Xilinx' standalone driver `XilinxProcessorIPLib/drivers/zdma` in its `embeddedsw`
  repository (MIT), and its example for the write-only mode, read for facts: the registers and
  their reset values, the numbers of the states, that the byte count is cleared by writing it
  back, and that a write-only transfer repeats 2 words of data on the MPSoC's ADMA and 4 on the others.
- Linux's binding `xlnx,zynqmp-dma-1.0.yaml` and device tree `zynqmp.dtsi`, for names, addresses and
  interrupts, and `drivers/dma/xilinx/zynqmp_dma.c`, for how it starts a channel and handles
  its interrupts.
- QEMU's `hw/dma/xlnx-zdma.c`, read for what the model does and leaves out.

No code was taken from any of them. The technical reference manual (UG1085) was not at hand.

## What the platform has to provide

- Register set 0, at least 0x204 bytes, 32-bit accesses, and interrupt 0. Each channel is a
  device, as in the device tree.
- Register set 1: the memory that clients may reach, below 4 GiB of size and inside 49 bits
  of address. The device tree has no such entry. The board has to add it, for example with the
  on-chip memory. Without it the driver does not bind: a client must not reach any address it likes.
- Clocks and power that are on. The binding's `xlnx,bus-width` is not needed.

## Behaviour

- Only the simple mode, where registers describe one transfer. Descriptors in memory are not used.
- Data of a client goes through 16 KiB of DMA memory of the driver. Copies and fills inside the
  window go straight, in parts of up to 1 MiB. Each part takes one interrupt.
- "Over fetch" is off, so the channel does not read past the end of what it was asked for.
- The 8 bytes of a fill are in both halves of the data registers, so the width of the bus
  makes no difference. Fills are multiples of 16 bytes for the same reason.
- All settings are written for each transfer. So nothing has to be restored on resume. Suspend
  waits for the request in the channel, and the others stay in the queue.
- A client's unbind waits for the part in the channel, a second at most.
- A transfer without an interrupt completes after a second. One that does not end is told to
  stop. No request is accepted until the channel says that it is idle.
- If the channel is still busy three seconds after its client's unbind, the driver unbinds all the
  same and gives up its DMA memory, 16 KiB, because the channel may still write to it.

## Open questions

- A DMA engine is a service for other drivers more than a device of its own. UDI has no
  metalanguage for that, and `udi_x_platform.h` only a draft of "DMA channels". These operations
  are private until there is one. They are close to those of `udi_sifive_pdma`.

## Limits

- Versal Gen 2 (`amd,versal2-dma-1.0`) has its interrupt registers elsewhere and is not matched.
- No descriptors, flow control or rate control, and no fixed addresses for peripherals.
- The channel is not coherent with the CPU's caches here, though `dma-coherent` boards could be. The
  window has to be memory that the CPUs do not cache, or keep coherent themselves.
- What a channel does with a transfer when it is disabled in the middle is not documented in
  the sources above. The driver only relies on the state it reports.

## Public test

`make check-qtest GROUP=zynqmp-dma` runs this driver on all 24 channels of QEMU 8.2.2's `xlnx-zcu102` and
`xlnx-versal-virt`. See its [README](../../tests/qtest/zynqmp-dma/README.md). In the model a
transfer takes no time and never fails, so errors and long transfers are injected.

Tried once by hand, and not in the test because the test counts lost memory as a failure: a channel that
never ends. The driver unbinds after 4 s and loses the 16 KiB.

Untested: failed allocations at bind. The driver has not run on real hardware.
