# udi_usbd provenance

Original code for this port (BSD 2-clause, as the file header says).

- The enumeration order (reset, 8-byte device descriptor at address 0 for
  bMaxPacketSize0, SET_ADDRESS, full device descriptor, configuration
  descriptor, SET_CONFIGURATION) and the timings (100 ms connect debounce,
  10 ms reset recovery, 2 ms set-address recovery, rounded up to 10 ms)
  come from the USB 2.0 specification, chapters 7.1.7.3 and 9.2.6, and
  match what OpenBSD's `usbd_new_device()` (sys/dev/usb/usb_subr.c, ISC
  licence, commit a4690fe69398) does.  No code was copied from it.
- The metalanguages it speaks, udi_usbhc and udi_usbdi, are this port's own
  (meta/usbhc, meta/usbdi; see USB_DESIGN.md).  The OpenUSBDI 0.9 draft was
  a reference for udi_usbdi's shape only.
