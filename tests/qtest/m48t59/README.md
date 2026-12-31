# m48t59

[`udi_m48t59`](../../../drivers/udi_m48t59/PROVENANCE.md) on the four battery-backed
RAMs of QEMU 8.2.2.

    make check-qtest GROUP=m48t59

| Case | QEMU device | Machine |
|---|---|---|
| `sun4u`, `sun4u-ticks` | `sysbus-m48t59` | `sun4u`, on the I/O side of PCI bus A |
| `sparcstation`, `sparcstation-ticks` | `sysbus-m48t08` | `SS-5` |
| `prep`, `prep-ticks` | `isa-m48t59`, I/O ports 0x74 to 0x77 | `40p` |
| `jazz` | `ds1225y` | `magnum` |

* The clock reads the time that QEMU was started with. Five times, among them a leap
  day and the first and last year, are set, found in the registers and read back.
  Eight impossible times and an alarm are refused. A stopped clock is invalid
  until it is set. The calibration is kept.
* For three seconds of real time the last second of a year is set again and again. The
  model's clock goes on between two registers, and no carry may be lost or doubled.
* `*-ticks`: the clock goes on to 2000-01-01 or to a leap day at the exact second.
* All of the RAM is compared with the chip. On the Suns it has the MAC address and
  the firmware variable of QEMU's command line, on `magnum` the contents of a file.
  After writes of 1 to 1027 bytes nothing else has changed, and the file has them too.
  Requests that reach the clock's registers are refused.
* A clock request is answered while the RAM is being read. Unbind ends five
  outstanding reads. A clock request that arrives after the clock was unbound is ended as well.
  Bound again, the driver finds the same data.
* `no-chip` and `half-chip`: the driver does not bind to ports that nothing decodes, nor to
  a register set that is too small.

The model has no such errors, so these registers are injected: seconds that
change during a read, a month that is not BCD, a time that is not taken, a control
register that does not answer, and RAM that keeps its old data. Not on `prep`, where all
registers have the same address.

`make check-qtest-faults GROUP=m48t59` expects another day, reads the clock a second
late, and changes a byte of the RAM or of the file. Each run must fail.

The test itself opens the PCI bridge of `sun4u`, as the firmware does. On `40p`
QEMU puts nothing into the RAM without its default devices, so the test does.

Not tested:

* The alarm and the watchdog, which the driver does not offer.
* Whether the READ and WRITE bits hold the registers. The model ignores both, and its WRITE
  bit always reads as 1.
* An unbind while a trans list runs or a clock request waits. This host finishes a
  trans list before anything else runs.

When a time is set, the model takes the difference to the host's clock, even with
`-rtc clock=vm`. The cases that set one therefore use `clock=host` and allow for 40
seconds of real time. The others are exact.
