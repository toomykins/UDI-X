# udi_rtl8139

RealTek RTL8139 Fast Ethernet controllers (PCI ID 10ec:8139) as a `udi_nic`
provider.

## Sources

The code is original. Hardware facts come from:

* RealTek, *RTL8139D(L)* data sheet, revision 1.11 (2001-11-09): registers,
  receive ring, version IDs.
* RealTek, *RTL8139(A/B) Programming guide*, V0.1 (1999-01-15): the order of
  steps after a receive overrun, transmit underruns, the receive FIFO
  threshold.
* QEMU 9.2 `hw/net/rtl8139.c`, read for its behaviour: it restarts the ring
  when RCR is written, not when the receiver is enabled.
* Linux 6.17 `8139too.c`, read for one fact: a frame length of `0xfff0` means
  that the chip is still writing the frame.

No QEMU or Linux code was copied. The structure of the driver, with
interpreted register scripts and one engine per flow, follows this project's
`udi_em`.

The D data sheet says that reading the interrupt status register clears it,
the programming guide that writing ones does. The driver reads, then writes.

## Behaviour

* The receive ring is 16 KiB. Frames wrap around its end and are copied to
  the client's buffer. Frames over 1518 bytes without the FCS are dropped.
* A receive header that cannot be right restarts the receiver, as nothing
  after it can be trusted. So does a frame that stays incomplete for two
  seconds.
* The four transmit descriptors have 2 KiB buffers. Short frames are padded
  to 60 bytes with zeros. If nothing has been sent for two seconds, the chip
  is reset and frames in its descriptors are dropped.
* Without a link, frames wait for it.
* Every half second a timer does what an interrupt should have done.
* `ADD_MULTI`, `DEL_MULTI`, all-multicast, promiscuous mode, reading the
  address and `HW_RESET` work. Setting another address returns
  `UDI_STAT_NOT_SUPPORTED`.
* The answer to a filter request comes when the chip has the filter, and the
  answer to `HW_RESET` when the chip runs again. A change of promiscuous mode
  stops the receiver for a moment, and frames are lost meanwhile. Without a
  link or while the interface is down the answer comes at once, and the filter
  is set later.
* A card that does not leave reset, or has no unicast address, is refused.
* If the chip does not stop on unbind, its DMA memory is given up, not freed.

## Tests

`make check-group GROUP=rtl8139`, `check-group-rv64` and
`check-group-arm64` with QEMU 8.2.2, `-device rtl8139`. The device has no variants
and presents itself as an RTL8139C+. See the
[test](../../host/minikernel/groups/rtl8139/README.md).

A failed bind for a multicast address (`mac=01:54:00:81:39:0c`) was only
tried by hand, on x86-64.

## Limits

* When the client returns a receive block after the answer to its unbind
  request, the environment frees the block but not its buffer.
* Never run on a real chip. From the documents only: transmit errors and
  underruns, receive errors, 10 Mbit/s, half duplex, PCI errors, a reset that
  fails, and the steps that a real chip needs after an overrun.
* The descriptor rings, checksum offload and VLAN tags of the C+ are not
  used, nor are wake-on-LAN and the EEPROM.
* Registers are used through memory BAR 1, interrupts are INTx.
* The matching covers all chips with this ID. The driver prints which one it
  found.
