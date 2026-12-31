# udi_versal_usb2: provenance

Original code of this project, BSD 3-clause. Its structure is that of `udi_mxs_usbphy`.

## Sources of the hardware facts

- QEMU's `hw/usb/xlnx-versal-usb2-ctrl-regs.c` and `hw/usb/xlnx-usb-subsystem.c` (source of
  9.2.50, checked by running 8.2.2), for the registers and their reset values. No code
  was taken from them.
- Linux 6.17.7's `drivers/usb/dwc3/dwc3-xilinx.c`, for the node and its name. No code was
  taken from it.

AMD's register reference was not at hand.

## Interface

A `udi_gio` provider with the custom operations of `versal_usb2_gio.h`: read the registers,
clear the errors, and switch coherent DMA. The draft interfaces have none for the glue
around a controller.

Open questions:

- Who binds the wrapper before the controller in it? They are two nodes, and `udi_xhci`
  has no parent but its bus. If firmware left the controller unable to master the bus,
  the platform must offer the wrapper first.
- Who decides on coherent DMA? It must match how the environment treats DMA memory, so
  the driver leaves it as it was found.

## Tested

`make check-qtest GROUP=xhci-platform` on xlnx-versal-virt in QEMU 8.2.2. The model keeps
the registers and nothing depends on them: its controller works whatever they say, and it
never reports an error. The test lays one over the register.

## Limits

- Clocks, resets and the PHY belong to the platform.
- The node has no interrupt, so errors are only seen by asking.
- `BUS_FILTER`, `PORT` and `JITTER_ADJUST` stay as they were found.
- There is no ID register. A node is refused if its settings do not read back.
- Never run on hardware.
