# udi_imx_timer

A driver for two timers of the i.MX processors, the General Purpose Timer (GPT)
and the Enhanced Periodic Interrupt Timer (EPIT).

## Sources

The code is original. The part that is the same for all timers,
[`../common/timer/timer_core.c`](../common/timer/timer_core.h), was developed from
this project's `udi_mcf_timer`, which is under the same licence. The hardware facts
come from

* chapter 38, "General Purpose Timer", of the i.MX53 Reference Manual, Rev. 1A,
  Freescale, March 2011,
* Linux 6.17's `timer-imx-gpt.c` for the crystal clock of the i.MX6 and i.MX7, and
  its device trees for names and addresses,
* QEMU 9.2's `hw/timer/imx_gpt.c`, `hw/timer/imx_epit.c` and their headers for the
  registers of the EPIT and for what the models do.

No Linux or QEMU code was copied. A manual with the EPIT could not be obtained. That
one of its periods is LR + 1 ticks is an assumption.

## Interface

Each device is one `udi_gio` child with one timer and the operations of
[`timer_gio.h`](../common/timer/timer_gio.h), a draft of version 0.9: start once or
repeatedly, stop, read, and an event for each expiry.

| `compatible` | Clock with `plat_clock_frequency` | Without |
|---|---|---|
| `fsl,imx25-gpt`, `fsl,imx31-gpt`, `fsl,imx6ul-gpt` | ipg_clk_highfreq | refused |
| `fsl,imx6q-gpt` | ipg_clk_highfreq | crystal / 8, 3 MHz |
| `fsl,imx7d-gpt` | ipg_clk_highfreq | crystal, 24 MHz |
| `fsl,imx25-epit`, `fsl,imx31-epit`, `fsl,imx6q-epit`, `fsl,imx6ul-epit` | ipg_clk_highfreq | refused |

`plat_clock_frequency` is the rate of ipg_clk_highfreq ("per" in Linux), from 1 MHz to
1 GHz. Of the names of the EPIT only `fsl,imx25-epit` is in Linux's device trees. The
others follow its pattern.

Periods go from 10 us, our limit, to 4294967295 * 4096 clocks, which is 3 days at 66
MHz. The prescaler is the smallest that lets the period fit the 32-bit counter.

## Behaviour

* A repeating GPT is in restart mode with OCR1, a repeating EPIT in reload mode.
* Neither can stop by itself. For one expiry the counter runs through all 32 bits, so
  it does not come by the compare value again before the driver has stopped it.
* The timer goes on while the CPU waits for an interrupt (WAITEN), and stands still in
  the deeper low-power modes.
* The bind resets the device, tests a register and lets the counter run for 20 us. It
  fails if nothing answers, if the counter stands still, or without an interrupt. Do
  not describe the timer that the system itself uses.
* The number of expiries counts interrupts. If one is held up for more than a period,
  an expiry is lost.
* The driver relies on the environment to deliver an interrupt before the completion
  of a register access that came after it. UDI does not promise this order.
* `SUSPEND` does nothing. If the timer loses its registers, START is needed.

Open questions, for `timer_gio.h`: one child for all timers of a device, or one for
each, and how a client learns which timer keeps running in which sleep state.

## Tests

`make check-qtest GROUP=imx-timers` with QEMU 8.2.2: `imx25.gpt`, `imx31.gpt`, `imx6.gpt`,
`imx6ul.gpt`, `imx7.gpt` and `imx.epit` on five boards. See the
[test](../../tests/qtest/imx-timers/README.md).

## Limits

* Never run on hardware.
* The i.MX7 can divide the crystal's clock before it reaches the prescaler. Linux divides
  by 8 there. The driver does not, as QEMU's model ignores that field. If a chip needs
  the slower clock, give it `plat_clock_frequency`, as Linux's device tree does. QEMU's
  i.MX7 lacks that clock, so this choice is only tested to be refused there.
* The first i.MX6Q silicon, revision 1.0, does not have the 3 MHz clock, according to
  Linux. The bind should find a counter that stands still. Give it `plat_clock_frequency`.
* The i.MX6DL and i.MX6SX need another setting for the crystal, and the i.MX1 to i.MX27
  have a different GPT. None of them is matched.
* Capture inputs, the output pins, compare channels 2 and 3, the 32 kHz clock and the
  external clock are not used.
* An interrupt that arrives while a START is under way is untested, as register accesses
  are over at once in the test host. A START stops the timer first: what arrives before
  that has completed is dropped, and what arrives after it counts for the new run.
