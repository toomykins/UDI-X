# drivers/udi_smsc: provenance

- **Upstream:** OpenBSD `src`, `sys/dev/usb/if_smsc.c` revision 1.39
  (2024/05/23) and `sys/dev/usb/if_smscreg.h` revision 1.6 (2022/01/09),
  fetched from github.com/openbsd/src master (commit 4c5aa40da527,
  2026-12-15).  Device IDs from `sys/dev/usb/usbdevs`.  `crc32_be` is
  OpenBSD's `ether_crc32_be` (sys/net/if_ethersubr.c, BSD).
- **Licence:** BSD 2-clause (Ben Gray 2012, FreeBSD origin); the notice
  is kept in `smsc.c`.  The UDI port's own code is BSD 2-clause,
  "Copyright (c) 2026 the UDI-X port authors."
- **What was taken:** register access, `smsc_chip_init` (order and
  values), `smsc_setmacaddress`, `smsc_iff` and its hash,
  `smsc_miibus_*` (MII access), `smsc_miibus_statchg` (duplex, flow,
  AFC), `smsc_rxeof`/`smsc_encap` framing, the register definitions
  needed (inlined in `smsc.c`).
- **Changed** (listed in the header of `smsc.c`): turbo mode on with
  aligned RX walking and FCS stripped, BURST_CAP 32 / 16 KiB transfers,
  MII_BUSY set on access, the PHY driven directly with its interrupt on
  the interrupt endpoint, ALLMULTI honoured, a made-up MAC when there is
  no EEPROM.
- No firmware.  No Linux code.  The test model was written by another agent
  from memory of the public LAN9512 datasheet (the PDF was unreachable),
  without seeing this driver or OpenBSD's.
