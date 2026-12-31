# udi_xhci: provenance

Original code of this project. `xhci.c` keeps the BSD 2-clause notice it came with.
This file covers the platform match, the DWC_usb3 setup and the 64-bit DMA addresses.
Comments in `xhci.c` have the sources of the rest.

## Sources of the hardware facts

- xHCI 1.2, for the registers, contexts and rings.
- Linux 6.17.7's `drivers/usb/dwc3/core.h` and `core.c`, for the global registers of the
  DWC_usb3, the 100 ms of core reset when it changes roles, and that its PHYs must be
  awake for that. `drivers/usb/host/xhci-plat.c`, for the names of the nodes. No code
  was taken from them.
- QEMU's `hw/usb/hcd-dwc3.c` and `hw/usb/hcd-xhci-sysbus.c` (source of 9.2.50, checked by
  running 8.2.2), for what the models have. No code was taken from them.

Synopsys' databook is not public and was not at hand.

## Tested

`make check-qtest GROUP=xhci-platform`, in QEMU 8.2.2: `sysbus-xhci` on sbsa-ref (all RAM
above 1 TiB) and microvm, `usb_dwc3` on xlnx-zcu102 and xlnx-versal-virt.

## Limits

- Clocks, resets, PHYs and port power of a platform node belong to the platform.
- `dr_mode` is not among the attributes of a node. A dual-role DWC_usb3 that the board
  uses as a device must not be offered to this driver: it would make it a host.
- Only DWC_usb3 (ID 0x5533). The DWC_usb31 and DWC_usb32 are refused.
- `GUSB3PIPECTL` is written only if `GHWPARAMS3` reports a USB 3 PHY. QEMU's model
  reports none, so that write was never tested. Only the first PHY of each kind is woken.
- None of the quirks in Linux's `snps,*` properties.
- 64-bit DMA only on the platform bus. PCI cards stay below 4 GiB, as before.
- The platform and DWC_usb3 parts have never run on hardware.
