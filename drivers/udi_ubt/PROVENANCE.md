# udi_ubt provenance

Ported (structure and USB facts) from NetBSD, BSD licences, notices kept
in `ubt.c`:

| | |
|---|---|
| Upstream | NetBSD src, `sys/dev/usb/ubt.c` |
| Version | `$NetBSD: ubt.c,v 1.67 2024/07/05 04:31:52 rin Exp $` (trunk, fetched 2026-12-14 from github.com/NetBSD/src) |
| Licences | Copyright (c) 2006 Itronix Inc. (BSD 3-clause, Iain Hibbert); Copyright (c) 2002, 2003 The NetBSD Foundation, Inc. (BSD 2-clause, Lennart Augustsson, David Sainty) |
| Our part | Copyright (c) 2026 the UDI-X port authors, BSD 2-clause |

What came from it:
- endpoint discovery on interface 0: the first interrupt IN, bulk IN and
  bulk OUT endpoint (`ubt_attach`);
- the HCI command as a control request `UT_WRITE_CLASS_DEVICE` (0x20),
  bRequest 0, wValue 0, wIndex 0, data = the packet without the H4 byte
  (`ubt_xmit_cmd_start`);
- one command and one ACL write on the wire at a time, in queue order
  (`ubt_xmit_cmd`, `ubt_xmit_acl`);
- CLEAR_HALT on a stalled ACL pipe, then carry on
  (`ubt_xmit_acl_complete`, `ubt_recv_acl_complete`);
- the 2048-byte ACL receive limit (`UBT_BUFSIZ_ACL`, 2047 there).

What is different (our own code):
- the IN pipes are reassembled as byte streams by the HCI header length
  (NetBSD hands each completed USB transfer up as one packet), so a
  device that sends no zero-length packet after a packet whose length
  is a multiple of wMaxPacketSize still frames correctly;
- backpressure: a whole packet that finds no free rx cb stops that pipe
  (the device NAKs) instead of being dropped;
- the udi_usbdi client / udi_x_bt provider skeleton, after this
  project's `drivers/udi_uhid`;
- not ported: SCO over isochronous pipes (`ubt_set_isoc_config`,
  `ubt_xmit_sco*`, `ubt_recv_sco*`): udi_usbdi has no isochronous
  transfers yet; sysctl and statistics.

Also read (facts only): Bluetooth Core Specification Vol 4 Part B (USB
transport: class E0/01/01, endpoint layout, SCO alternate settings) and
Vol 2 Part E 5.4 (packet headers).

No Linux code was used.  The device model the driver is tested against
was written by a separate agent from the
public specifications, without reading this driver or any Bluetooth
driver/emulator source.

## Firmware

None is needed or loaded for the EeePC 901's module; see BT_DESIGN.md,
"Firmware".  The DFU interface (class FE/01/01) is never touched.
