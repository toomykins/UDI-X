# Provenance: shrkudi

- Origin: the Project UDI reference implementation, release 2001-09-30, with
  its notices and licence unchanged. `README` lists the cards of its authors.
- Changes for this port are in the Git history. The ones below come from
  running the driver against QEMU's `tulip` device. Their text is original.
- Sources of hardware facts: the driver's own register definitions (`shrk.h`),
  which follow the 21140A and 21143 hardware reference manuals named in
  `README`, and the behaviour of QEMU's `hw/net/tulip.c`. The manuals
  themselves were not at hand. No code was taken from QEMU or Linux.

The original driver works with QEMU's model: it passed ARP, pings and every
frame length at the first attempt. The errors below are in paths that this
does not reach, or that only show later.

## Changes, December 2026

1. **Interrupts.** The preprocessing list looked at all status bits, also at
   ones that raise no interrupt, and so could claim an interrupt of another
   device. It now looks at the enabled bits, returns `UDI_INTR_UNCLAIMED`
   otherwise, and masks the chip when it uses the last event control block.
   Early receive interrupts are no longer enabled.
2. **Received frames.** Frames with an error status were delivered, and the
   device's length was used unchecked. They are now dropped and counted, and
   the buffer is used again. Each descriptor has 2048 bytes in two halves, so
   no frame of the chip needs a second one. A failed buffer map is not an
   assertion any more.
3. **Transmission.** A packet was given to the chip before `udi_dma_sync`, and
   its control block could be returned while the call still used it. Cleaning
   the ring advanced the wrong index and lost control blocks. Completion
   interrupts could stay away if packets had several descriptors, and one was
   dropped if the previous one was still on its way to the primary region.
   Frames of other lengths than 14 to 1514 bytes are dropped.
4. **Link.** The timer wrote the MII command into the scratch space of a
   control block without any, which damaged the heap, and read back 0. The
   driver then took the chip for one without a PHY, three seconds after the
   enable, and reported 10 Mbit/s. The PHY's status and the partner's
   abilities now give speed and duplex at once.
5. **Control requests.** Filter changes were acknowledged before the chip had
   them, used the list of changed groups for the complete one, and were lost
   with a reset. They now run one after the other with link changes, enable,
   disable, statistics and resets. `UDI_NIC_HW_RESET` resets the chip. Over 14
   groups open the group filter.
6. **Faults.** After a bus error, or if the oldest descriptor does not move
   between two polls of the link (3 s each), the chip is reset and packets
   that wait are sent afterwards.
7. **Leaving.** `UDI_DMGMT_UNBIND` was acknowledged and nothing done, and the
   bus was unbound when the network client left. A client can now leave and
   return. Unbinding stops the chip, detaches the interrupt, unbinds from the
   bus and frees everything.
8. **A bind that fails.** The driver did not notice a missing chip until a
   client came. It now resets the chip first and refuses to bind if the bus
   mode register does not keep its value, or if the serial ROM holds no
   station address.
9. **Smaller errors**, found by a review. With 256 or more transmit buffers
   configured, an 8-bit counter made the driver allocate for ever. The
   descriptor rings were allocated for output only, although the chip writes
   the status back. Reading the station address into a buffer of less than six
   bytes was an invalid buffer operation. If no receive buffer could be mapped,
   nothing tried again. A disable was lost while an enable waited.

## Tests

`make check-group GROUP=tulip`, see
[its README](../../../host/minikernel/groups/tulip/README.md), and
`make mock`, which runs the driver in a Linux process against
`tests/models/tulip.c`.

## Known gaps

- QEMU's model has one PHY that always has a link at 100 Mbit/s full duplex.
  Loss of the link, 10 Mbit/s, half duplex and the 21140 cards without a PHY
  are untested here. So are bus errors, underruns, collisions and transmit
  errors, which the model never reports.
- Multicast filters are perfect ones. The hash filter is not used.
- `UDI_NIC_BAD_RXPKT` is not supported, and no checksum is offloaded.
  `UDI_NIC_GET_CURR_MAC` and `UDI_NIC_GET_FACT_MAC` need a data buffer.
- Suspend and resume use the paths of reset and disable, but no test asks
  for them.
- A client that leaves or disables before its enable is answered is handled
  by the control engine, but the network mapper here never does that.
- These changes have not run on a real card.
