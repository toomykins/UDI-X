# sunxi-wdt

[`udi_sunxi_wdt`](../../../drivers/udi_sunxi_wdt/PROVENANCE.md) on `orangepi-pc`. QEMU
reports an expiry instead of resetting, and it counts in virtual time.

    make check-qtest GROUP=sunxi-wdt

* Timeouts of 0.5, 2, 8 and 16 s are rounded as documented, set in the mode
  register, and expire on time to within 11 ms.
* A timeout out of range is refused.
* Pinged every 1.5 s, a watchdog of 2 s does not expire. It does 2 s after the
  last ping.
* STOP clears the enable bit and nothing expires.
* Unbind leaves the watchdog running, as `udi_x_wdt` demands.

`make check-qtest-faults GROUP=sunxi-wdt` leaves out the pings and must fail.

The reset itself is not carried out.
