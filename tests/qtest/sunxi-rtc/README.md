# sunxi-rtc

[`udi_sunxi_rtc`](../../../drivers/udi_sunxi_rtc/PROVENANCE.md) on `orangepi-pc`
(cases `clock` and `busy`) and, with the A10's register layout and its base year 2010, on
`cubieboard` (`a10-clock` and `a10-busy`).

    make check-qtest GROUP=sunxi-rtc

* The clock reads the time that QEMU was started with.
* Three times, among them a leap day, are set and read back. The registers hold
  the expected bits. Five impossible times and an alarm are refused.
* A clock that was never set is marked invalid. A read across midnight, with an
  injected old date, is repeated.
* A clock that stays busy gives an error after 50 ms. Unbind ends a request
  that waits for it.

`make check-qtest-faults GROUP=sunxi-rtc` expects another day and must fail.

The model does not advance the time. The driver uses no interrupt.
