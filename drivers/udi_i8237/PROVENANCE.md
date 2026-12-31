# udi_i8237

A driver for the two Intel 8237 DMA controllers of a PC/AT, and for those in
Intel's 82374EB (EISA System Component), which reach memory above 16 MiB. It
moves the data of old ISA devices such as floppy controllers and sound cards.

## Sources

The code is original. The part that reads a running count follows this
project's [`isadma.c`](../common/isadma/isadma.c). These supplied facts, and no
code was copied from them:

* The 8237A and the port assignment of the PC/AT as generally described, as in
  `isadma.c`: the second controller moves words, its registers are two ports
  apart, and a page register holds address bits 16 to 23. The 8237A's datasheet
  was not at hand.
* Intel, "82420 PCIset ISA and EISA Bridges", March 1993, the part on the 82374EB:
  the high page registers from port 0x480 (3.2.14, 6.7.1), which the chip clears
  when the low page or the address is written, the high counts, which it clears
  with the low ones (3.2.10), and the scatter/gather commands (3.2.21).
* QEMU 9.2 `hw/dma/i8257.c`, `hw/dma/i82374.c`, `hw/isa/i82378.c`: how the
  models differ. The stop command is 0x42, the only one that QEMU takes without
  a message.

## Interface

[`i8237_gio.h`](i8237_gio.h) defines a `udi_gio` provider, version 0.9, with
seven children: channels 0 to 3 and 5 to 7. Channel 4 connects the controllers.
Each bound channel has a DMA buffer of 32 KiB that belongs to the driver.
Clients read and write it, start and stop the channel, ask for its state and
wait for its end.

Open questions, for whoever designs an interface for this:

* Should the environment own these controllers, rather than a driver? UDI 1.01
  excludes "slave DMA (using shared DMA controllers on the motherboard)" from its
  System Bus Binding. In this tree there are two answers. Drivers such as
  [`udi_sb16`](../udi_sb16/PROVENANCE.md) program their own channel through a
  register set that the bus bridge adds ([`isadma.h`](../common/isadma/isadma.h)).
  This driver owns the controllers instead. **The two must not be used at the
  same time**: a bind resets both controllers, and the host has to see to it.
* For owning them speaks that the status register loses its terminal count bits
  for all four channels when it is read, and that the byte flip-flop is shared.
  Against it, that a device driver needs a second parent, and that the data is
  copied once more. No driver of this tree is a client yet.
* The PC's controllers are presented as a PCI function with vendor 0x5043 and
  device 0x0200, the number of their PnP ID PNP0200. Those of the 82374 are a
  node on the platform bus with the `compatible` string `intel,82374`, which is our
  own. `udiprops.txt` lists the register sets.

## Behaviour

* A bind resets both controllers, checks that an address register keeps a
  number, and opens the cascade. On the 82374 it also stops scatter/gather on
  each channel.
* All channels work at the same time. Register access is one trans list after
  the other.
* A start writes the count and reads it back. If the count is wrong the channel
  stays closed. The high page register comes last, and then the channel is opened.
* The controllers have no interrupt. While a client waits for an end the driver
  looks every 5 ms. Clients whose device interrupts need no wait.
* At the end the driver closes the channel, unless it is cyclic. An 8237
  does that itself. QEMU's does not.
* Unbind closes the channel first and frees the buffer afterwards.

## Tests

QEMU 8.2.2:

* [`make check-i8237`](../../host/minikernel/groups/i8237/README.md): `i8257` of
  the machine `pc`, x86-64, with a floppy controller and three sound cards.
* [`make check-qtest GROUP=i8237`](../../tests/qtest/i8237/README.md): `i82374`
  with its `i8257` on the PowerPC machine `40p` and the Alpha machine `clipper`.

## Limits

* No real hardware was used.
* The high page registers have eight bits in the hardware and seven in QEMU. The
  driver uses seven, so its buffers are below 2 GiB.
* QEMU's `i82374` ignores the scatter/gather registers. The driver only
  stops them.
* Only single transfers, with rising addresses. No demand or block mode, no
  transfer from memory to memory, no software requests, and none of the 82374's
  other timings and widths. Its extended mode registers (0x40B, 0x4D6) have to be as
  after a reset of the machine. The driver does not write them, and its reset of the
  controllers does not either.
* No test covers a failed transaction.
* On a board whose PCI bridge gives memory another address on the bus, the host has to
  give bus addresses, as always. QEMU's boards do not translate ISA DMA.
* Suspend and resume do nothing.
