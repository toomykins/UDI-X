# cmsdk

The peripherals of Arm's Cortex-M System Design Kit and what surrounds them on the MPS2 and
MPS3 boards, in QEMU's `mps2-an385`, `mps2-an511`, `mps2-an505` and `mps3-an547`, and the
watchdog of `lm3s6965evb`.

    make check-qtest GROUP=cmsdk
    make check-qtest-faults GROUP=cmsdk

| Driver | QEMU's devices | Source |
|---|---|---|
| [`udi_cmsdk_uart`](../../../drivers/udi_cmsdk_uart/PROVENANCE.md) | `cmsdk-apb-uart` | `uart.c` |
| [`udi_cmsdk_timer`](../../../drivers/udi_cmsdk_timer/PROVENANCE.md) | `cmsdk-apb-timer`, `cmsdk-apb-dualtimer` | `timers.c` |
| [`udi_sse_timer`](../../../drivers/udi_sse_timer/PROVENANCE.md) | `sse-timer` | `timers.c` |
| [`udi_sse_counter`](../../../drivers/udi_sse_counter/PROVENANCE.md) | `sse-counter` | `counter.c` |
| [`udi_cmsdk_wdt`](../../../drivers/udi_cmsdk_wdt/PROVENANCE.md) | `cmsdk-apb-watchdog`, `luminary-watchdog` | `wdt.c` |
| [`udi_versatile_sysreg`](../../../drivers/udi_versatile_sysreg/PROVENANCE.md) | `mps2-fpgaio`, `mps2-scc` | `fpga.c` |

The boards with TrustZone give their peripherals to the non-secure world first, as
their firmware would.

## UART

The test is at the other end of the line. It checks data in both directions, the divisor,
XON/XOFF, overruns, FLUSH, DRAIN and unbind on six UARTs, with combined interrupts and with
separate ones in both orders, and on one without any. `uart-choice` has devices that the driver refuses.

## Timers

The checks are those of [`checks/timer.h`](../../../host/qtest/checks/timer.h), as in
[`sp804`](../sp804/README.md): limits, periods, single runs, the time read while the timer
runs, late interrupts, refusals and unbind, compared with QEMU's virtual clock and the
registers. The `-long` cases go to the longest period, `-shared` refuse the interrupts of
another device, and `-gone` lose the device, refuse seven wrong IDs and bind again.

The system counter runs from the start in the `an547-timers` and `ssetimer-` cases, as if
firmware had started it.

## System counter

First the timer finds a counter that stands still and is not bound. The counter's driver starts
it, and then the timer binds. The count is compared with the status frame and with the
virtual clock, at the full rate, half of it and three times. Ten periods of the timer take
twice as long at half the rate. The count passes the end of its low half.

## Watchdogs

Timeouts from 10 ms to 30 s expire on time by the QMP event `WATCHDOG`, with the interrupt half
way. With a ping every 1.5 s one of 2 s does not. The driver finds a running watchdog again
after a new bind. Suspend stops Arm's, and is refused on the Stellaris, like STOP. The
`-reset` cases let QEMU reset the machine. `watchdog-errors` has registers that do not keep
their value, requests that wait for a resume, and what firmware may leave behind.

## FPGA registers

Each LED, the counter with three prescalers, all clocks of the serial communication controller
and one that is set are compared with the registers. The buttons and switches do not exist
in the models, so the test supplies their values. It also supplies a controller that is late,
busy or dead.

## What QEMU 8.2.2 does differently

* The watchdog counts while it is off, see the driver's
  [limits](../../../drivers/udi_cmsdk_wdt/PROVENANCE.md#limits). The test resets the machine
  before it starts a watchdog that was off for longer than its timeout.
* The system timer never comes back from an alarm that does not fall on a whole nanosecond,
  because a qtest's clock stands still meanwhile. So all its periods are multiples of 125 ns.
  In an emulation that runs, the clock goes on and the alarm is only tried again.
* The FPGAIO counter of `mps3-an547` runs with 20 MHz. The board's clock should be 25 MHz.
* Its fourth system timer, at 0x48003000, does not answer. The test uses the first and third.

## Not tested

* The 32 kHz timer of the SSE subsystems. The driver refuses such a clock.
* `mps2-an386`, `-an500`, `-an521` and `mps3-an524`, which have the same devices.
* That the UART driver clears the overrun flag. The model never sets it, so the test only
  supplies its value.
* The Stellaris watchdog's bit for the debugger: the model does not have it.
