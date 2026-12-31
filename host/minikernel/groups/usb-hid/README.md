# usb-hid

QEMU's `usb-kbd`, `usb-mouse`, `usb-tablet` and `usb-wacom-tablet` through
[`udi_uhid`](../../../../drivers/udi_uhid/PROVENANCE.md), on x86-64, RV64 and
AArch64. `make check-usb-hid` boots four times:

| Boot | Controller | Devices |
|---|---|---|
| plain | `qemu-xhci` | High speed, the PenPartner at full speed |
| `ohci` | `pci-ohci` | Full speed, with `usb_version=1` |
| `ehci` | `ich9-usb-ehci1` | High speed. The PenPartner is on a `pci-ohci`, as EHCI has no full speed |
| `wrong` | `qemu-xhci` | The tablet is sent to a place one unit off |

`drive.py` puts keys, buttons and positions into QEMU with QMP, works out the
input events from the HID usage tables and gives them to the guest. Exactly
these must arrive, in order, with the right device, usage, kind and value.
The checks:

* Keyboard: letters, two modifiers, and a seventh key that only appears after
  one of six is released.
* Mouse: three buttons, motion, motion that takes three reports, the wheel in
  both directions.
* Tablet: five positions with the corners, a position that does not change,
  one axis alone, three buttons and the wheel.
* PenPartner: its position at the start, three positions in its own
  resolution, tip, barrel button and eraser.
* All four are pulled out with a key or button held. The guest sees them
  leave. New ones in the same ports work. This happens twice, and the second
  time the guest's heap must not be larger than the first.
* The controllers raised interrupts.
* All four drivers unbind while their report transfers wait. Later input
  causes no events.

The `wrong` boot shows that the comparison can fail. The guest must report
one failure.

Not tested here: keyboard LEDs, for which the shared input client has no
request, and descriptors that the driver refuses. No QEMU device has one.
`make components` tests the descriptor parser with those.
