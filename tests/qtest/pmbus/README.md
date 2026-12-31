# pmbus

[`udi_pmbus`](../../../drivers/udi_pmbus/PROVENANCE.md) with each PMBus chip in QEMU, on bus 15 of
`ast2600-evb`, and four at once on R_TWI of `orangepi-pc`.

    make check-qtest GROUP=pmbus

The test sets a measurement as a property of the QEMU device and compares it with what a client
gets. It reads and writes limits and settings on the bus itself, past the driver.

* `dmpvr`: ISL69259, ISL69260, RAA229004 and RAA228000 on one bus, every channel over the whole
  range, limits, and the status with a page for each output.
* `adm1266`: 17 voltages, with exponents from -16 to 3 that differ from page to page.
* `adm1272`: values and limits against the test's own formula, with each of the four ranges, and
  that a chip which measures once goes on measuring. Its configuration comes back. Shunts other
  than the default one are checked by calling the driver's `number.c` alone.
* `read-only`: an ADM1272 that must be left alone.
* `max31785`: duty, speed and automatic control of a fan, by speed too if the firmware had that, a
  setting that the chip does not take, that the old settings come back at unbind, also if the chip
  does not answer once, and a fan that is not there.
* `max34451`: 16 voltages, 5 temperatures, limits and status.
* `currents`: a MAX34451 with other uses for some inputs, and with an old and a new revision.
* `sunxi`: four chips, with 32 requests at once.
* `wrong`: other chips than described, and none at all. The driver refuses them.

The first two, `adm1272`, `max31785` and `max34451` also check wrong requests, a chip that does
not answer, a bus that another master wins, and unbind with requests in the queue and one on the
wire.

## What the models lack

The test puts bytes on the bus in the place of those that the controller receives for
temperatures of the ADM1272, temperatures and voltages of the MAX31785, and currents and the
revision of the MAX34451. This does check the page, as the test counts the transfers, and the
command, as the models complain about those that a page does not have.

A model fan makes three turns for each step of its setting. The models have limits of 0 where real
chips have none. They do not implement packet error checking or write protection: a limit that is
not taken comes from bytes on the bus too.

QEMU also has these chips for `npcm750-evb`. There is no driver for the SMBus controller of that
board yet.

`make check-qtest-faults GROUP=pmbus` sets another value than the test expects, has two channels in
the wrong order, or withholds the interrupts. Each run must fail.
