# udi_i8042 provenance

Original code for this port (BSD 2-clause).  Written from:

- IBM Personal System/2 Hardware Interface Technical Reference: the
  keyboard/auxiliary device controller (status register, controller
  command byte, commands 20/60/A7/A8/A9/AA/AB/AD/AE/D4), the keyboard
  command set (FF reset and the BAT codes AA/FC, F0 select scan set,
  ED set LEDs, F4 enable, FA acknowledge, FE resend) and the auxiliary
  device (mouse) command set and 3-byte data packet.
- Microsoft Keyboard Scan Code Specification, revision 1.3a: scan code
  set 2 and its HID usage mapping, the E0 and E1 prefixes, the Print
  Screen and Pause sequences, the consumer and system control keys.
- Microsoft IntelliMouse PS/2 notes: the 200/100/80 sample-rate
  sequence, device ID 3 and the fourth (wheel) packet byte.
- HID Usage Tables (usb.org): pages 0x01, 0x07, 0x08, 0x09, 0x0C.
- This project's meta/input/udi_x_input.h and drivers/udi_uhid (same
  project, same authors) for the provider skeleton and batch rules.

No code was copied from Linux (i8042, atkbd, psmouse), any BSD (pckbc,
pckbd, pms) or any other driver.  The host model was written by a separate author from the same public
documents who did not read this driver, and this driver was written
without reading the model.
