# udi_sifive_prci provenance

Original code for this port (BSD-3-Clause): the clocks and resets (PRCI) of SiFive's
FU540 and FE310, as a provider of the `udi_x_clk` and `udi_x_reset` 0x091 drafts. The
skeleton comes from this project's `drivers/udi_sifive_wdt`, and the children for the
consumers follow `drivers/udi_sun8i_ccu`.

## Sources

- SiFive, "FU540-C000 Manual" v1.0, chapter 7, and "FE310-G000 Manual", the chapter on
  clocks.
- Linux's `include/dt-bindings/clock/sifive-fu540-prci.h` for the numbers of the clocks,
  and one fact from `drivers/clk/sifive/sifive-prci.h`: the enable bit of a PLL's output
  is bit 31 there. In the manual it is bit 24. No code was taken from Linux.
- QEMU's `hw/misc/sifive_u_prci.c` and `sifive_e_prci.c`, read for what the models leave
  out. No code was taken from them.

## What the platform has to provide

- Register set 0, at least 0x30 bytes (FU540) or 0x10 (FE310), 32-bit accesses.
- `plat_clock_frequency`: the crystal, 1 to 100 MHz.
- `prci_hfrosc_hz`, optional, FE310 only: the ring oscillator before its divider. It
  differs from chip to chip, 72 MHz being the nominal value. Without it, the rates that
  depend on it are reported as 0, which means unknown.

## Clocks and resets

| FU540 clock | Consumers can |
| --- | --- |
| 0 COREPLL | read the rate. It is what the CPU gets, so the crystal's if that is selected |
| 1 DDRPLL | read the rate |
| 2 GEMGXLPLL | switch it and set its rate, 37.5 MHz and up |
| 3 TLCLK | read the rate |

Resets have the numbers of their bits: 0 to 3 are the memory's and can only be read. 5 is
the Ethernet controller's.

| FE310 clock | Consumers can |
| --- | --- |
| 0 hfclk, for the CPU and all devices | read the rate |
| 1 the crystal | switch it |
| 2 the ring oscillator, after its divider | switch it |
| 3 the PLL, after its divider | read the rate |

There is no device tree binding for the FE310. These numbers and the name
`sifive,fe310-g000-prci` are this driver's own.

## Behaviour

- Nothing is changed at bind.
- The Ethernet clock is stopped while its PLL gets a new rate. If the PLL does not lock
  within about 10 ms, the request fails and the clock stays off, also for a consumer that
  holds it. The next SET_RATE or ENABLE that works turns it on again. ENABLE fails while the
  PLL is not locked.
- The driver writes both candidates for the enable bit and takes either for "on".
- An oscillator that the CPU runs on is never turned off.

## Limits

- The rate of the CPU cannot be set. All other drivers learn their clock's rate at bind,
  and there is no way yet to tell them of a new one.
- Suspend and resume do nothing. The FE310 loses these registers in its sleep mode.
- The FU740 has more PLLs and is not supported.

## Public test

`make check-qtest GROUP=sifive` runs this driver on QEMU's `sifive_u` and `sifive_e`. See
its [README](../../tests/qtest/sifive/README.md). In the models no clock depends on these
registers, so the test shows what is written and reported, not what a chip makes of it.

The driver has not run on real hardware.
