# bcm2835-wdt

[`udi_bcm2835_wdt`](../../../drivers/udi_bcm2835_wdt/PROVENANCE.md) on `raspi0`, through
its `udi_gio` operations.

    make check-qtest GROUP=bcm2835-wdt

* `watchdog`: START, PING, STOP and STATUS, with the counter and control registers
  read behind the driver's back. Arguments out of range are refused before they
  reach the hardware. A block that reads all ones is not written. Unbind
  stops the watchdog.
* `reset`, `halt`: the partition number is stored bit by bit, and QEMU reports a reset
  or a shutdown.
* `reasons`: four values of the status register at bind are decoded.

`make check-qtest-faults GROUP=bcm2835-wdt` expects a wrong timeout and a wrong
partition, and makes the block read all ones. Each run must fail.

The model does not count down. It resets the machine as soon as the watchdog is
armed, which the test turns into a QEMU event. So an expiry after the timeout is
**not** tested. The status bits for reset reasons are written by the test.
