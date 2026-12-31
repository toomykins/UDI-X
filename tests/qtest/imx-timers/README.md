# imx-timers

[`udi_imx_timer`](../../../drivers/udi_imx_timer/PROVENANCE.md) on all GPTs and EPITs of
five i.MX boards. The checks are in [`checks/timer.h`](../../../host/qtest/checks/timer.h).
Times are compared with QEMU's virtual clock, and settings with the registers.

    make check-qtest GROUP=imx-timers

| Cases | Device | Timers |
|---|---|---|
| `imx25-gpt`, `imx31-gpt`, `imx6-gpt`, `imx6ul-gpt` | `imx25.gpt`, `imx31.gpt`, `imx6.gpt`, `imx6ul.gpt` | 4, 1, 1, 2, with the clock of the CCM |
| `imx6-gpt-crystal`, `imx7-gpt` | `imx6.gpt`, `imx7.gpt` | 1, 4, with the crystal's clock |
| `imx25-epit`, `imx31-epit`, `imx6-epit`, `imx6ul-epit` | `imx.epit` | 2 each |

These cases do the following on each timer:

* The shortest and the longest period work, and no others.
* Periods of 100 us, 1 ms and 7.654321 ms have the right registers, are reported as
  the hardware rounds them, and give the right number of events in time. A single
  period is not over 10 us before its time and is over 10 us after it.
* Read every 37 to 86 us, number times period plus time never goes back and keeps up
  with the virtual clock. A counter value that cannot be is not believed.
* An expiry whose interrupt is held up is counted by READ, and only once. READ also
  gets the time right if the timer expires meanwhile.
* A timer that runs once gives one event and is off. START drops an old expiry.
* START begins from zero, STOP stops, and 18 bad requests change nothing.
* Unbind answers six requests and leaves all timers off.

`gpt-long`, `epit-long` and `crystal-long` have periods on both sides of the point where
the prescaler is needed, and up to the longest, of 5, 3 and 8 days. `together` runs a GPT
and an EPIT. `gpt-shared` and `epit-shared` refuse the interrupts of another device.
`gpt-gone` and `epit-gone` lose the device, refuse ten wrong ones each and bind again.
`dead-clock` gives the i.MX7 a clock that its model does not have, and is refused.

`make check-qtest-faults GROUP=imx-timers` withholds the interrupts, starts another
period and starts a timer behind the driver's back. Each run must fail.

In the models a period of a repeating timer is one tick shorter than its registers say,
and the rate of the counter is cut to whole hertz. The checks allow for just that. The
clock rates are those of the models after a reset. The models do not have the i.MX7's
bit to let the crystal's clock in or its divider, the low-power modes, the pins and the
capture registers.
