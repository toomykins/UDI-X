# drivers/udi_cdce: provenance

- Written for this project from the public specifications: USB Class
  Definitions for Communications Devices 1.2 (ECM 1.2, NCM 1.0
  subclasses), and Microsoft's Remote NDIS Specification 1.0 (message
  formats, OIDs).  BSD 2-clause, "Copyright (c) 2026 the UDI-X port
  authors."
- OpenBSD `sys/dev/usb/if_cdce.c` 1.83 and `if_urndis.c` 1.75 were read
  for orientation only (how a CDC/RNDIS host driver is structured); no
  code was copied and their vendor quirk tables (Zaurus CRC32 trailer,
  swapped Union descriptors) are not carried.
- QEMU's `hw/usb/dev-network.c` (v8.2.2, GPL) was read to know what the
  test device (QEMU usb-net) offers; nothing of it is in the driver.
