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
  declares a Wheel.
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
