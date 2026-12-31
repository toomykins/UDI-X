# udi_uhid provenance

Original code for this port (BSD 2-clause).  Written from:

- USB Device Class Definition for Human Interface Devices (HID) 1.11
  (usb.org): the boot interface subclass and protocol codes (4.2, 4.3);
  the class-specific requests SET_REPORT, SET_IDLE and SET_PROTOCOL
  (7.2.2, 7.2.4, 7.2.6); the boot keyboard and boot mouse input reports
  and the boot keyboard LED output report (Appendix B.1, B.2); the
  keyboard key array and the ErrorRollOver phantom state (Appendix C);
  the HID descriptor and GET_DESCRIPTOR(Report) (7.1, 6.2.1) and the
  report descriptor's short items (6.2.2), read to see whether a mouse
  declares a Wheel, and to find the axes, buttons and wheel of a tablet;
  logical ranges (6.2.2.7) and values outside them (5.10).
- HID Usage Tables (usb.org): Generic Desktop page 0x01 (X, Y, Wheel),
  Keyboard/Keypad page 0x07 (error codes 0x01..0x03, modifiers
  0xE0..0xE7), LED page 0x08, Button page 0x09.
- USB 2.0 chapter 9 for the interface and endpoint descriptor layouts.
- This project's own metalanguage headers, meta/usbdi/udi_usbdi.h and
  meta/input/udi_x_input.h, and drivers/udi_umass (same project, same
  authors) for the udi_usbdi client skeleton.

No code was copied from Linux, any BSD, or any other HID driver.  The
host harness's device models were deliberately not
read while writing this driver, so that a test against them is an
independent cross-check of two readings of the specification.  Later
fixes made while testing against the UHCI model (the wheel probe) were
decided from the specification, not copied from the model; the model
author did not read this driver either.

## Tablets

`hidmouse.h` parses the report descriptor of a mouse or of a pointer with
absolute axes. `test.c` tests it alone, also with 400000 damaged and random
descriptors under the address and undefined-behaviour sanitizers (`make
components`).

An interface of class 3, subclass 0 is taken if its descriptor has absolute X
and Y of 2 to 16 bits, in one report, in a top-level collection for a mouse or
a pointer. The positions are scaled to the range of `udi_x_input`. The first
three buttons and a wheel are used, other fields are ignored. Descriptors
longer than 256 bytes and reports longer than 64 bytes are refused. So are
touch screens and pens that describe a digitizer, joysticks and long items.
The manifest matches QEMU's IDs only, 0627:0001. For another absolute pointer
add a `device` line.

The Wacom PenPartner, 056a:0000, says it is a boot mouse and its descriptor
gives only vendor-defined bytes for the pen. Wacom publishes no
specification that we know of. These facts were read in Linux 6.17.7,
`drivers/hid/wacom_wac.c` and `wacom_sys.c` (GPL), and in QEMU,
`hw/usb/dev-wacom.c` (MIT). No code was copied:

- Feature report 2 with the value 2 turns the pen reports on.
- Pen report 2 has 7 bytes: ID, X and Y in 16 bits with the low byte first,
  flags (0x20 eraser, 0x40 barrel button) and a signed pressure.
- X goes to 5040 and Y to 3780. The tip counts as down above pressure -80
  and if the eraser is not in use. That the eraser touches above the same
  pressure is our assumption.

The pen is an absolute pointer to the client: button 1 is the tip, 2 the
barrel button and 3 the eraser. `udi_x_input` names a pen kind, but does not
say yet which events a pen sends. Pressure and the pen's range are therefore
not reported, and `UDI_X_INPUT_KIND_PEN` is not set. This is an open question
for the metalanguage. The driver leaves the device in pen mode at unbind.

## Tested

[`groups/usb-hid`](../../host/minikernel/groups/usb-hid/README.md) runs with
QEMU 8.2.2 on x86-64, RV64 and AArch64: `usb-kbd`, `usb-mouse` and
`usb-tablet` as USB 2.0 devices on xHCI and EHCI and as USB 1 devices
(`usb_version=1`) on OHCI, `usb-wacom-tablet` on xHCI and OHCI.

Untested: a real PenPartner or other tablet, keyboard LEDs in that group,
and descriptors with report IDs outside the unit test.
