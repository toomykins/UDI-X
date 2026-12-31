# zynqmp-dma

[`udi_zynqmp_dma`](../../../drivers/udi_zynqmp_dma/PROVENANCE.md) on QEMU's `xlnx.zdma`: the 8
GDMA channels (128-bit bus) and 8 ADMA channels (64-bit) of `xlnx-zcu102`, and the 8 ADMA channels
(128-bit) of `xlnx-versal-virt`.

    make check-qtest GROUP=zynqmp-dma

The window of the GDMA channels is 3 MiB of RAM, that of the ADMA channels 64 KiB of on-chip memory.
The test fills and reads this memory itself, with 4 KiB on each side that must not change.

* `gdma0-3`, `gdma4-7`, `adma0-3`, `adma4-7`, `versal0-3`, `versal4-7`: reads and writes of 1 byte to
  64 KiB, copies of up to 1.5 MiB and fills of up to 3 MiB on each channel, and requests on
  four channels at the same time. Each transfer takes one interrupt of its own channel, and the channel's
  count of bytes is right.
* `high`, `versal-high`: a window across 36 GiB, in the RAM above 4 GiB. Transfers begin below,
  above and on the border.
* `errors`: requests outside the window, that overlap or are not aligned do not reach the channel.
  Injected: errors on the bus with and without an end, a register that does not keep its
  value, a transfer that does not end, one that vanishes, and registers that read as ones. An interrupt that
  nobody asked for is masked, one of somebody else is refused, and lost ones cost a second.
* `unbind`, `versal-unbind`: all requests are ended, and unbind waits for a channel that is busy. A
  channel that somebody else uses is refused and not written to (injected).
* `choice`: too few registers, no interrupt, no window and a window beyond 49 bits are refused.
* `suspend`: waits for the request in the channel. The next one runs after resume, with
  registers that the test has changed meanwhile.

In the model a transfer takes no time: it ends within the write that starts it. So no real transfer
overlaps another. The model ignores errors on the bus, burst lengths and cache attributes.

`make check-qtest-faults GROUP=zynqmp-dma` changes one bit of what was written, copied or filled,
looks at the wrong half of the RAM, and withholds the interrupts. Each run must fail.
