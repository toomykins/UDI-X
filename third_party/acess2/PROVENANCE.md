# Provenance: Acess2 UDI ne2000 driver

- Upstream: https://github.com/thepowersgang/acess2 (John Hodge, "thePowersGang")
- Pinned commit: `de2e8acad7ca6079d7b392a2e18932b5acf2e174` (2023-11-11, "UDI net_ne2000 - (minor) Indenting tweak")
- Vendored: `COPYING` (repo root) and `UDI/drivers/net_ne2000/` at that commit, at the same paths.
- Licence: zlib (`COPYING`). The driver files have no licence header of their own; the repo-root `COPYING` covers them. Per its clause 2, every file we change is marked "altered" in a header comment, and the change is listed below.
- Imported untouched in the first commit; every fix is a separate later commit.

SHA-256 of the files as imported:

```
0b11ed528171b6c1eedaaff24076b5aa3c13a2a5a0211e383cf541fa569b4980  COPYING
af10fe65c016d36ef72c591af4275a928fc4a3ea38b7fa8a9a8ebf10f8a0e45f  UDI/drivers/net_ne2000/ne2000_common.h
c531611c1579431d189f22204f75e13e7bede973bd0a95e5135eb424e04e8a21  UDI/drivers/net_ne2000/ne2000_core.c
b79b97680aee05e22b64e8e9f1f73d99058001da180cabc444b75c625328a512  UDI/drivers/net_ne2000/ne2000_hw.h
525202ad402d7acca932b17df31ab57fa0cf1aaf1992389824d67999b196fd76  UDI/drivers/net_ne2000/ne2000_pio.h
06a67ac1810140d43f4ff16e04ef7189bcd38f80017fea3501deec8218f3e32c  UDI/drivers/net_ne2000/ne2000_rx.c
3020a485354c1b658fe80db0ee6a848dd539feb77b54f5957e38aaa37b5d78f1  UDI/drivers/net_ne2000/ne2000_tx.c
9998618953c03eaa2c6650d26138da21322d38ab65daaec2358335f8fc246346  UDI/drivers/net_ne2000/udiprops.txt
```

## Changes we made to the driver

1. **Movable memory for udi_pio_trans mem_ptr** (ne2000_common.h, ne2000_core.c, ne2000_rx.c, ne2000_tx.c; marked `[UDI port fix 1]`).
   - Bug: udi_pio_trans got &rdata->macaddr, &rdata->rx_next_page and &tx_buf->buf_size as mem_ptr. Core spec 5.2.1 requires movable memory (udi_mem_alloc with UDI_MEM_MOVABLE), and the Tx case also read a udi_size_t as 2 bytes, so it was little-endian only.
   - Symptom on the QEMU model: The environment's PIO alignment assert (udi_piotrans.c:517) fired at bind.
   - Change: Three movable blocks (MAC, next Rx page, Tx length) are allocated in bind; the MAC is copied out after the reset. Change 17 keeps its block, as each reset needs it.

2. **Answer every enumeration level** (ne2000_core.c; marked `[UDI port fix 2]`).
   - Bug: udi_enumerate_req fell to udi_assert for UDI_ENUMERATE_NEW, DIRECTED and RELEASE, which the management agent sends after DONE.
   - Symptom on the QEMU model: assert "invalid enumeration_level" right after bind.
   - Change: NEW and DIRECTED answer UDI_ENUMERATE_FAILED (no children); RELEASE answers UDI_ENUMERATE_RELEASED.

3. **Reset the card before arming the interrupt** (ne2000_core.c; marked `[UDI port fix 3]`).
   - Bug: Bind attached the interrupt (whose arm step, label 0 of the IRQACK list, sets IMR = 0x3F) and only then ran the reset list, which writes IMR = 0.
   - Symptom on the QEMU model: IMR stayed 0: the chip never raised an interrupt.
   - Change: Order is now: PIO maps, memory, reset, interrupt channel, attach, event CBs, channel_event_complete.

4. **Report link up** (ne2000_core.c, ne2000_common.h; marked `[UDI port fix 4]`).
   - Bug: The driver never called udi_nsr_status_ind, and the NSR keeps the link down until told.
   - Symptom on the QEMU model: Link down for ever (nic_link -2).
   - Change: After a successful enable, a UDI_NIC_STATUS_CB_NUM CB carries UDI_NIC_LINK_UP (QEMU's ne2k_pci has no link state).

5. **Give the nsr tx cbs** (ne2000_core.c, ne2000_common.h; marked `[UDI port fix 5]`).
   - Bug: An ND must hand its Tx CBs to the NSR with udi_nsr_tx_rdy. This driver allocated none.
   - Symptom on the QEMU model: udi_nd_tx_req was never called; nothing was transmitted.
   - Change: Four UDI_NIC_TX_CB_NUM CBs are allocated on the Tx channel in bind and posted at enable.

6. **Odd-length tx frames** (ne2000_pio.h; marked `[UDI port fix 6]`).
   - Bug: The Tx list wrote len/2 words to the data port. For an odd length the last byte was never written, so the remote byte count never reached 0, and the following wait for ISR.RDC spun for ever.
   - Symptom on the QEMU model: Hang inside udi_pio_trans on the first odd-length frame.
   - Change: The last byte is written as one more word.

7. **Use the buffer udi_pio_trans and udi_buf_write return** (ne2000_rx.c, ne2000_tx.c; marked `[UDI port fix 7]`).
   - Bug: Both callbacks pass new_buf, which replaces the buffer passed in. The driver kept using the old one.
   - Symptom on the QEMU model: SIGSEGV in the NSR on a freed Tx buffer; stale Rx buffers.
   - Change: tx_buf and rx_buf are set from new_buf in the callbacks.

8. **Rx buffer size and frame length** (ne2000_rx.c; marked `[UDI port fix 8]`).
   - Bug: The Rx list copies whole 256-byte pages (252 bytes of the first), up to 1532 bytes for a 1514-byte frame, into a 1520-byte buffer. That write was also an insert in front of whatever the reused buffer held. The frame length given to the NSR was the chip's count, which includes its 4-byte receive header.
   - Symptom on the QEMU model: PIO assert writing past the buffer on large frames; every frame 4 bytes too long.
   - Change: udi_buf_write of 1536 bytes replaces the buffer's contents; length = count - 4.

9. **Pstop one past the last rx page** (ne2000_pio.h; marked `[UDI port fix 9]`).
   - Bug: The reset list set PSTOP = the last Rx page, so the chip wrapped one page earlier than the Rx list does.
   - Symptom on the QEMU model: Frames that wrapped the ring came out corrupted.
   - Change: PSTOP = last Rx page + 1.

10. **Rx: read the ring until empty, wait for cbs, skip bad frames** (ne2000_common.h, ne2000_pio.h, ne2000_rx.c; marked `[UDI port fix 10]`).
   - Bug: One frame was read per Rx interrupt, so a second frame already in the ring waited for the next interrupt. A frame that came while no Rx CB was free was never read: the ring filled and the chip stopped. The header was not checked, and BNRY was set to the last page read rather than one before the next frame.
   - Symptom on the QEMU model: Hang when two frames arrived before the driver ran (host burst test).
   - Change: The Rx list returns 0 when the ring is empty (CURR = next page) and 1 for a skipped frame (no RSR.PRX, or a count outside 18..1522), and sets BNRY = next - 1. The driver keeps one read in flight and reads until empty. With no CB it leaves the frames in the ring until udi_nd_rx_rdy brings one (the chip drops what does not fit).

11. **Drop the RTL8129 device line** (udiprops.txt; marked `[UDI port fix 11]`).
   - Bug: udiprops.txt claimed 10ec:8129, the Realtek RTL8129. That is an 8139-family chip with its own register set, not an NE2000 clone like the RTL8029.
   - Symptom: none on QEMU, which has no RTL8129. The host PCI matcher uses udiprops to decide which driver to bind. On a machine with an RTL8129, this driver would bind it and drive NE2000 registers at it.
   - Change: the device line is commented out; its message 102 stays, unused.

12. **Interrupt list** (ne2000_pio.h, ne2000_hw.h; marked `[UDI port fix 12]`).
   - Bug: An interrupt of another device on the line was answered with UDI_INTR_NO_EVENT, which claims it. Labels 2 and 3, for a dispatcher that runs out of event CBs, did nothing: the line stayed active. Label 0 cleared all status, and with it frames that had come meanwhile.
   - Symptom on the QEMU model: none by itself. Another driver on the line would lose interrupts if its handler came later.
   - Change: Only the six enabled bits count and are cleared. Nothing set, or all ones, returns UDI_INTR_UNCLAIMED. Label 2 masks the chip until label 0. The three error counters are read, as that ends ISR.CNT.

13. **Bounded waits and a check for the card** (ne2000_pio.h; marked `[UDI port fix 13]`).
   - Bug: The waits for ISR.RST after a reset and for ISR.RDC before a transmission had no end.
   - Symptom on the QEMU model: UDI stands still if the card's registers read as zeros.
   - Change: 3 ms and 1 ms, then the list returns 1. The reset list also reads CURR back.

14. **Failures in the bind** (ne2000_core.c; marked `[UDI port fix 14]`).
   - Bug: The status of bus_bind_ack and of the reset was ignored. A refused interrupt attachment left the bind without an answer. The DMA constraints and the attachment CB were never freed.
   - Symptom on the QEMU model: A card that is not there got bound, with the address ff:ff:ff:ff:ff:ff.
   - Change: Each failure answers UDI_CHANNEL_BOUND with UDI_STAT_CANNOT_BIND. An address that no station can have counts as one.

15. **Send one frame after the other** (ne2000_tx.c, ne2000_core.c, ne2000_common.h; marked `[UDI port fix 15]`).
   - Bug: Each frame was written into the chip at once, also over one that the chip was still sending. Only the first CB of a chain was used. Frames shorter than 60 bytes went out as they were, longer ones than the chip's buffer were not refused, and a CB without a buffer was a NULL access.
   - Symptom on the QEMU model: Short frames arrive with their short length. QEMU sends within the write of CMD.TXP, so the rest does not show.
   - Change: Frames wait until PTX or TXE reports the end of the one before. Short frames are padded with zeros. Other lengths than 14 to 1514 are dropped and counted. The buffer is freed when the frame has been sent.

16. **Distrust the receive header** (ne2000_pio.h, ne2000_rx.c; marked `[UDI port fix 16]`).
   - Bug: The next page came from the header unchecked. A value outside the ring, or the frame's own page, left the driver reading the wrong place, or the same place for ever. A count from 0x8000 passed the length check as a negative number. rx_valid and addr_match were not set. Each frame in the ring cost a level of nested callbacks.
   - Symptom on the QEMU model: none, as its headers are right.
   - Change: Such a header, or 64 frames of a bad length in a row, resets the card. Frames of a bad length are counted. A loop replaces the nesting.

17. **Control requests, disable and reset** (all files; marked `[UDI port fix 17]`).
   - Bug: udi_nd_ctrl_req, udi_nd_info_req and udi_nd_disable_req were empty functions: the NSR waited for ever. RCR = 0x0F, which the comment calls promiscuous, stored frames with errors and runts instead, and the group filter was left as it was. PAR0-5 were never written, so a real chip has no station address. An overflow of the ring left the receiver stopped. Nothing noticed a transmitter that stands still.
   - Symptom on the QEMU model: No answer to control requests. No multicast frame arrives, or any, by chance.
   - Change: All requests of the metalanguage but UDI_NIC_BAD_RXPKT work. They run one after the other. The driver resets the card after an overflow and if a frame has not been sent for two to three seconds, and then sends what waits. Frames that were in the card are lost, while a stop, read and restart of the chip could keep them. A timer looks at the ring once per second, in case an interrupt got lost.

18. **Unbind** (ne2000_core.c, ne2000_rx.c, ne2000_tx.c, ne2000_common.h; marked `[UDI port fix 18]`).
   - Bug: The unbind, device management and final cleanup requests and all channel events were empty functions.
   - Symptom on the QEMU model: The driver cannot be unloaded: the management agent waits for ever.
   - Change: An NSR can leave and return. UDI_DMGMT_UNBIND stops the card, detaches the interrupt, unbinds from the bus and frees everything, also after a bind that failed.

19. **Errors found by a review** (ne2000_pio.h, ne2000_core.c; marked `[UDI port fix 19]`).
   - Bug: An odd frame length went into the remote byte count, while the chip gets 16-bit words. A chip that counts down in twos need not report the end of the transfer. After a reset, an interrupt from before it could be taken for the end of a later frame, and the next frame would overwrite that one. A restart set IMR also while the dispatcher had no event CB, and label 3 left it so. A disable was lost while an enable waited. A request for the station address without a buffer was an invalid buffer operation.
   - Symptom on the QEMU model: none. It ends the transfer at 0 or below, and sends within the write of CMD.TXP. The request without a buffer stopped the minikernel.
   - Change: The count is rounded up. The Tx list waits up to 2 ms while CMD.TXP is set. Label 3 clears IMR. The waiting enable is answered with UDI_STAT_TERMINATED, the request with UDI_STAT_NOT_UNDERSTOOD.

20. **NE2000 on the ISA bus** (udiprops.txt; marked `[UDI port fix 20]`).
   - The driver matched the PCI card only. UDI 1.01 has no binding for ISA, so the host presents a card at fixed ports as a function with vendor "PC" (0x5043) and the number of its PnP ID, PNP80D6. Register set 0 is its 32 ports and interrupt 0 its line. This is a convention of the hosts in this tree. The driver does not look for cards at other ports, and does not set the ports or line of a card without jumpers.

21. **Interrupts that are edges** (ne2000_pio.h; marked `[UDI port fix 21]`).
   - Bug: The interrupt list read ISR once and cleared what it had read. A reason that came in between kept the card's line active. The PC's interrupt controller waits for a rising edge on an ISA line, so no further interrupt came.
   - Symptom on QEMU's `ne2k_isa`: received frames waited up to a second for the timer, and transmissions ended with "transmitter stands still". A test with traffic both ways at once showed it within 15000 frames, mostly within 5000. PCI lines are level triggered and not affected.
   - Change: The list writes IMR = 0 and then the mask again. The line goes low, and rises if there is a reason left.

## Outside the driver

Bugs in our tree that this driver exposed, fixed there (not in these
files):
- `env/common/udi_mei.c` (2889e45): chain offsets for every op, so CBs
  after the first in an `udi_nd_rx_rdy` chain reach the driver with its
  channel and context.
- `env/common/udi_buf.c` (bdb21fe): `udi_buf_write` with a NULL source
  into an existing buffer allocates instead of deleting.
- `mapper/common/net` (6c4e19b): a state change made while a Tx-region
  command is in flight is deferred instead of lost, so LINK_UP straight
  after `enable_ack` works. **Still open:** any other command sent to
  the Tx region (`nsr_send_region` with the Tx region index) while one is
  in flight can still hit "Tx region busy!" and be dropped. The fix
  serialises state changes only.

## Tests

`make mock` runs the driver in a Linux process against a port of QEMU's
NE2000 model (`tests/models/ne2k.c`).
`make check-group GROUP=ne2k` runs it in a guest against QEMU's `ne2k_pci`:
see `host/minikernel/groups/ne2k/README.md`.
`make check-group GROUP=ne2k-isa` does the same with `ne2k_isa` on the `pc` and
`isapc` boards of QEMU 8.2.2: see `host/minikernel/groups/ne2k-isa/README.md`.

Facts about the chip for changes 12 to 19 come from the register section of
Realtek's RTL8019AS data sheet, the ISA sibling of the RTL8029, and from the
behaviour of QEMU's `hw/net/ne2000.c`. No code was taken from QEMU or Linux.

## Known gaps

QEMU's `ne2k_pci` and `ne2k_isa` cannot show these:
- The reset after a ring overflow (ISR.OVW). QEMU drops frames silently when
  the ring is full. `UDI_NIC_HW_RESET` and the other faults take the same path.
- TXE and RXE, the error counters and collisions. The model has no errors.
- Address matching with PAR0-5. The model compares with the PROM, so the test
  only reads the registers back.
- Link state. The driver reports a link at 10 Mbit/s half duplex when enabled
  and does not read the chip's configuration registers.
- The wait for CMD.TXP. The model never leaves the bit set.
- `UDI_NIC_GET_CURR_MAC` and `UDI_NIC_GET_FACT_MAC` need a data buffer.
- Suspend and resume, and a client that leaves or disables before its enable
  is answered. The code handles them, but nothing here asks for them.

Cards with an 8-bit data path (NE1000, or an NE2000 in an 8-bit slot) are not
supported: the driver moves 16-bit words and uses the 16 KiB at 0x4000.

The driver has not run on a real card.
