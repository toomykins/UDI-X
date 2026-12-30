# udi_rtc provenance

Original code for this port (BSD 2-clause).  Written from:

- Motorola MC146818A Real-Time Clock Plus RAM datasheet: the address
  map (time, alarm, registers A-D), the update cycle and UIP (set
  244 us before an update starts; while it reads 0 the time bytes may be
  read), the SET bit procedure for initialising the time, DM
  (binary/BCD), 24/12 and the 12-hour PM bit (bit 7 of the hour), the
  alarm "don't care" codes (top two bits 11), AF in register C (set on a
  match whatever AIE says; register C clears when read) and VRT in
  register D.
- The IBM PC/AT CMOS convention that byte 0x32 holds the century (BCD).
- This project's meta/rtc/udi_x_rtc.h, and drivers/udi_uhid (same
  project, same authors) for the provider-side skeleton.

No code was copied from Linux, any BSD, driver/udi_cmos or any other RTC
driver.  The host model was written by a
separate author from the datasheet who did not read this driver, and
this driver was written without reading the model.
