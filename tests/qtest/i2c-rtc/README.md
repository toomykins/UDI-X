# i2c-rtc

[`udi_ds1307`](../../../drivers/udi_ds1307/PROVENANCE.md), above `udi_i2cbus` and
`udi_mv64xxx_i2c`, with QEMU's `ds1338` on `orangepi-pc` and `cubieboard` and its
`m41t80` on `orangepi-pc`. They are added with `-device`. The boards that have them
built in, such as `versatilepb` and `sam460ex`, have I2C controllers without a
driver here.

    make check-qtest GROUP=i2c-rtc

* **Reading**: the time that QEMU started with, and three virtual seconds later the
  next year.
* **Setting** seven times, among them February 29th and the ends of the range. The
  bytes on the bus, from QEMU's trace, have to be right, and the registers, which an
  I2C master in the test reads. Ten impossible times and an alarm are refused.
* **States** that the model does not have, put into what the driver reads: halted
  oscillator, OSF, 12-hour format, registers full of ones, century bits. A setting
  clears OSF and leaves the square wave alone.
* **DS1307**: the profile, with the DS1338 as the chip. The control register is
  left alone.
* **M41T80**: the time and, as the model ignores writes, that a setting is
  reported as failed after its bytes were sent three times.
* **A memory in place of the clock**, `at24c-eeprom` at its address, for the DS1338
  and the M41T80. Twenty-one register contents, with 12-hour times before and after
  noon, stopped oscillators and impossible dates, have to be read right. After a
  setting over ones or zeros 32 registers are compared. This is the only place where
  a setting of the M41T80 succeeds.
* **Errors**: lost arbitrations, a bus error, a bus without interrupts, a clock
  that is absent, unbinding with a request outstanding, and binding again.
* **A clock and an EEPROM** on one bus, used at the same time.

`make check-qtest-faults GROUP=i2c-rtc` starts QEMU on another day, changes a
register behind the driver's back or in what is expected, and withholds the interrupts. Each run must fail.

QEMU's models:

* A DS1338 cannot be set right with `-rtc clock=vm`: `qemu_timedate_diff()` always
  uses the host's clock. The cases that set it use `clock=host`, so real time
  passes in them, and the test allows for up to 40 seconds.
* It applies each byte at once to the current date. A 31st written in February
  becomes a day in March, and only the driver's second try is right.
* Its weekday register is wrong after a change of the date. The weekday is checked
  on the bus only.
* The M41T80 is a second late, ignores writes, and counts weekdays from 0.
