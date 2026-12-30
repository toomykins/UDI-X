# drivers/usbnet: provenance

The shared USB Ethernet core (usbnet.h, usbnet_core.h) is this project's own
code, BSD 2-clause, "Copyright (c) 2026 the UDI-X port authors."
Its udi_nic ND side follows drivers/udi_em (origin/cloud/udi-em) and its
udi_usbdi client side follows drivers/udi_uhid; nothing is ported.
