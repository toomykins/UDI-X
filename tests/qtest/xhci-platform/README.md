# xhci-platform

[`udi_xhci`](../../../drivers/udi_xhci/PROVENANCE.md) with every xHCI that QEMU has on a
board instead of PCI, and [`udi_versal_usb2`](../../../drivers/udi_versal_usb2/PROVENANCE.md).

| Board | Controller |
|---|---|
| `sbsa-ref` | `sysbus-xhci`, with all RAM above 1 TiB |
| `microvm,usb=on` | `sysbus-xhci` |
| `xlnx-zcu102` | 2 `usb_dwc3` |
| `xlnx-versal-virt` | `usb_dwc3` in an `xlnx.versal-usb2`, with `xlnx.versal-usb2-ctrl-regs` |

    make check-qtest GROUP=xhci-platform

* Reads of 1 to 128 blocks equal the image, writes are found in it and the block before
  them is untouched. A medium error is reported and the next read works.
* One block takes less time than two of the driver's 10 ms polls, by interrupt.
* Keys pressed in QEMU arrive with the right usage. The disk runs at SuperSpeed, the
  keyboard at high speed, and on `microvm-hub` both at full speed behind a hub.
* On `sbsa-ref` the controller's memory is above 4 GiB.
* The disk is pulled during a read and plugged into every controller in turn.
* A DWC_usb3 left as a device is reset and made a host, and keeps the board's bus
  settings. One left as a host is not reset. The PHYs are woken.
* A host system error ends a read. The controller works after it is bound again.
* Refused: a controller that reads as all ones, does not get ready or fails at its
  start (it must be left stopped), a core with another ID, one that is only a device, one
  that does not become a host, and nodes with too few registers (`*-window`,
  `*-doorbells`, `*-small`).
* On the Versal a third device finds no slot, and the disk works on.
* `sbsa-ref-ports` has 30 ports, the most in QEMU. The disk also works when the
  capability registers say that port power is switched, which the model never does.
* The wrapper gets its settings, reports an error, refuses bad requests, and is refused
  if it does not take the settings.
* Unbind during a read leaves the controllers halted and nothing allocated.

At SuperSpeed QEMU ends a transfer at once. To have a read under way at an unplug or an
unbind, the test withholds interrupts for 3 ms: the command has then been sent and the
driver has not started the data.

`make check-qtest-faults GROUP=xhci-platform` withholds all interrupts, changes one bit on
the disk, changes one of what was written, presses another key, clears a core's bus
settings, and takes the bus from the Versal's controller. Each run must fail.

QEMU's DWC_usb3 is a host whatever `GCTL` says, and nothing there depends on the Versal's
wrapper. The test checks those registers, not their effect. The errors, IDs and modes that
the models never show are laid over their registers.
