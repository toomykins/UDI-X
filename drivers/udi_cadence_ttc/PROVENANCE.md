# udi_cadence_ttc

A driver for Cadence's Triple Timer Counter (`cdns,ttc`), of which the Xilinx Zynq-7000 has
two and the Zynq UltraScale+ (ZynqMP) four.

## Sources

The code is original. Its frame, from bind to unbind, comes from this project's
`udi_sunxi_timer`, and the arithmetic from `udi_mcf_timer`. The hardware facts come from

* Linux 6.17: `drivers/clocksource/timer-cadence-ttc.c` for the prescaler and the interrupt
  register that clears when it is read, and the device trees `zynq-7000.dtsi` and `zynqmp.dtsi` for
  names, addresses, interrupts and counter widths,
* QEMU's `hw/timer/cadence_ttc.c`, for what the model does.

No Linux or QEMU code was copied.

Xilinx's manuals, UG585 and for the ZynqMP UG1085, were not at hand. Compare the driver with them
before it is used on hardware.

## What the platform has to provide

* Register set 0, at least 0x6c bytes, 32-bit accesses, and three interrupts.
* `plat_clock_frequency`: the clock of the bus side, 1 MHz to 1 GHz. On a Zynq-7000 that is
  cpu_1x, which [`udi_zynq_slcr`](../udi_zynq_slcr/PROVENANCE.md) reports as clock 6.

## Interface

One `udi_gio` child for all three timers, with the operations in
[`../common/timer/timer_gio.h`](../common/timer/timer_gio.h), a draft of version 0.9.

Open question: whether timers deserve their own metalanguage. One child stands for all
of them, so two clients cannot share a device without a multiplexer.

## Behaviour

* A period is 10 us to 65535 * 65536 clocks, 32 s at 133 MHz. The driver takes the smallest
  prescaler with which it fits 16 bits, as that rounds least. The ZynqMP's counters have 32
  bits, of which it uses 16.
* The counter runs from 0 to INTERVAL and starts again, which is INTERVAL + 1 ticks. That is
  what QEMU does. Linux writes the number of ticks without taking one off.
* The hardware cannot run once. Whoever sees the expiry, the interrupt's
  preprocessing or a READ, stops the timer. How it runs is noted in the enable bit of an
  interrupt that this mode never raises.
* Reading the interrupt register clears it. If a READ sees an expiry before the interrupt is
  delivered, it counts it and sends the event itself. On a machine with several processors that
  interrupt may already be on its way. It is then not claimed.
* If a timer expires while its last interrupt is still on the way to the region, the
  preprocessing turns its interrupt off and leaves the flag. The bridge arms it again, so one
  more expiry is counted late, and any after that are missed.
* Bind looks for registers that keep what they are given, and stops all timers. Unbind stops
  them and turns their interrupts off.
* The count of expiries needs an environment that delivers interrupts and the completions of
  register accesses to the region in the order in which they happened. This one does.

## Tests

`make check-qtest GROUP=cadence-ttc` with QEMU 8.2.2: `xilinx-zynq-a9` and `xlnx-zcu102`. See the
[test](../../tests/qtest/cadence-ttc/README.md).

## Limits

* Never run on hardware.
* Not offered: the match registers, the waveform outputs, the external clocks, counting down
  and the event timer.
* The driver must not bind to a timer that the operating system uses as its own.
* Not tested: a client that keeps an event, a second client, which is refused, and a
  platform bus that refuses the bind or an interrupt. Nor is a client that unbinds while the
  driver stays. In the test both go, and either of them stops the timers. The requests that
  wait then are all ended before they reach the registers.
