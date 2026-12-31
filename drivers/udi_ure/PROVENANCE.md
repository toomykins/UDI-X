# drivers/udi_ure: provenance

- **Upstream:** OpenBSD `src`, `sys/dev/usb/if_ure.c` revision 1.39
  (2026/11/06) and `sys/dev/usb/if_urereg.h` revision 1.16 (2026/11/06),
  fetched from github.com/openbsd/src master (commit 4c5aa40da527,
  2026-12-15).  Device IDs from `sys/dev/usb/usbdevs` of the same commit.
- **Licence:** BSD 2-clause (Kevin Lo 2015, 2016, 2019; Jonathon
  Fletcher 2020).  The notice is kept in `ure.c` and `urereg.h`.  The
  UDI port's own code is BSD 3-clause, "Copyright (c) 2026 the UDI-X
  port authors."
- **What was taken:** the register protocol (`ure_ctl`, `ure_read_*`,
  `ure_write_*`, `ure_ocp_reg_*`), version detection, `ure_rtl8152_init`,
  `ure_rtl8153_init`, `ure_rtl8153b_init` (RTL8153B part),
  `ure_rtl8152_nic_reset`, `ure_rtl8153_nic_reset` (RTL8153/8153B
  parts), `ure_ifmedia_init`, `ure_iff`, `ure_reset`, `ure_link_state`,
  `ure_decap`, `ure_encap_txpkt` (no offloads); `urereg.h` is
  `if_urereg.h` with the kernel structures removed (every `#define`
  kept).  The sequences are written as operation tables in the same
  order with the same chip/speed conditions; see the header of `ure.c`
  for every change.
- **Not taken:** RTL8156/8156B/8157/8159 and RTL8153D support, firmware
  loading (`ure_loadfirmware`), mii(4)/rgephy(4) (the PHY is set up
  directly), VLAN and checksum offload, TX aggregation.
- No firmware blobs.  No Linux code.  The test model was written by another agent
  from the public Linux r8152 register documentation without seeing
  this driver or OpenBSD's.
- **Compared with the original:** `make check-portcmp` runs `if_ure.c`
  itself and this port against the same scripted device
  ([host/portcmp](../../host/portcmp/README.md)). Label: matches the original,
  but for the differences listed with their reasons in
  [`tests/portcmp/udi_ure/port.py`](../../tests/portcmp/udi_ure/port.py). That
  says nothing about a real adapter. The IDs of the PHYs in the script are
  assumed, not measured.
