# sunxi-ccu

[`udi_sun8i_ccu`](../../../drivers/udi_sun8i_ccu/PROVENANCE.md) against three
clock units: the H3's on `orangepi-pc` (case `h3`), the R40's on `bpim2u`
(`r40`) and the A10's on `cubieboard` (`a10`). Eight test clients take the
driver's four clock and four reset slots
([`qt_clk.h`](../../../host/qtest/mapper/qt_clk.h)).

    make check-qtest GROUP=sunxi-ccu

The test sets the registers past the driver and sees every register write in
QEMU's own trace.

* Rates of PLLs, buses, gates and SD/MMC clocks are those worked out by hand
  from three settings of the clock tree, and asking writes nothing.
* Of all numbers of the binding, exactly the expected ones switch one bit
  each, and no two share a bit. For 11 or 12 clocks and resets the bit is
  compared with the manual's, and its neighbours stay as they were.
* A bit that two consumers hold stays on until the last one lets go.
* Bad grants, unknown requests, and clocks and resets that must not be touched
  are refused.
* SET_RATE turns the PLL on first and then sets the clock, and reports a rate
  that is not above the one asked for. If the PLL's lock bit stays 0 (replaced
  in the driver's reads) it fails after 20 ms and the clock is as before. A PLL that locks
  late is waited for.
* Unbind with 8 requests waiting answers them and lets go of all that was held.
  Then the driver binds again.

`make check-qtest-faults GROUP=sunxi-ccu` lets the consumer take the next
number, or sets another PLL rate. Each run must fail.

QEMU gates and resets no device by these registers, so the checks end at the
registers. Its A10 model accepts writes to the gates, resets, APB1 and SD/MMC
clocks and reads them back as 0. There the test takes the written values from
the trace, and replaces what the driver reads to check that other bits stay.
The state that the driver reports for the A10's gates is checked only that way,
for one SD/MMC clock.
