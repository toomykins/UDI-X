# udi_hpet

A driver for the High Precision Event Timer of a PC: one counter and up to 32
timers that compare a value with it.

## Sources

The code is original. The hardware is the one of Intel's IA-PC HPET
Specification 1.0a, but the document could not be downloaded when this was
written. The register map and the rules for it come from three places, used
for facts only:

* QEMU's `hw/timer/hpet.c` (9.2) and the behaviour of QEMU 8.2.2.
* Linux's `hpet.h` and `arch/x86/kernel/hpet.c`: the write of a period 1 us
  after the first value, and the 128 ticks that some chips need to take a
  comparator.
* The registers themselves as QEMU 8.2.2 shows them.

No QEMU or Linux code was copied. The 64-bit multiplication and division and
the shape of the bind code are those of this project's drivers for the i.MX
timers, by the same authors. Their common code is for devices of the platform
bus with up to two counters of their own. It does not fit here, where all
timers share a counter.

## Interface

The driver has one `udi_gio` child for all timers, with the operations of
[`timer_gio.h`](../common/timer/timer_gio.h), like the other timer drivers.
[`hpet_gio.h`](hpet_gio.h) adds one that reads the main counter. Both are
drafts, version 0.9.

Open question: UDI 1.01 has no interface for clocks and timers. Custom
`udi_gio` operations need a client that knows these headers.

An HPET is on no bus that UDI 1.01 describes. The host presents it with the
attributes of a PCI function, vendor 0x5043 ("PC") and device 0x0103 (from
PNP0103). Register set 0 is the block of 1 KiB, usually at 0xFED00000.
`%isa_irq0` has the interrupt line. This is a convention of this project, not
of UDI.

## Behaviour

* Timers run in 32-bit mode, or have only 32 bits. A period is 10 us to
  2^31 - 1 ticks, which is 21 s at QEMU's 100 MHz and 150 s at the usual
  14.3 MHz.
* The number of expiries comes from the counter, so held up interrupts lose
  none, unless nobody looks for 2^32 ticks.
* If less than 128 ticks are left after a start, the first interrupt comes 2,
  4, 8 and so on periods after the start instead. So the event of a one-shot
  close to the minimum of 10 us can be late. The count stays right.
* Interrupts are level-triggered at the HPET. The driver works with a line
  that the host takes as edge-triggered, and leaves interrupts of other
  devices on it alone.
* After an interrupt the driver clears the status until it stays clear. After 8
  looks that still found something it goes on 1 ms later. With an edge-triggered
  line it would otherwise never hear of the timers again.
* A timer that cannot reach the host's line refuses to start. If none can,
  the driver still binds and offers the counter.
* The driver stops all timers when it binds. It leaves a running counter
  alone. One that it has started itself stops at unbind.
* It does not bind if the legacy replacement route is on. Timer 0 is then the
  system's clock.

## Tests

`make check-hpet` with QEMU 8.2.2, on the `q35` and `pc` boards. See the
[test](../../host/minikernel/groups/hpet/README.md). No other architecture of
the minikernel has an HPET.

QEMU 8.2 lowers the interrupt line that the *new* configuration of a timer
names, when that configuration switches it off. Clearing the line's number in
the same write left the old line up for ever, and all timers deaf. The driver
therefore switches a timer off in two steps.

## Limits

* Not tested on a real HPET. There, look at the 128 ticks and at the periodic
  mode first.
* QEMU interrupts at once when a comparator is set too late, where hardware
  waits for the next turn. So the tests show that a late start keeps the count
  right, but not what would happen without the check.
* No message signalled interrupts (FSB in the specification): the minikernel
  has only the 8259. The driver switches them off if firmware left them on.
* The legacy replacement route is never switched on, because it takes the
  interrupts of the PC's timer and clock chip away from the host.
* One interrupt line for all timers. Up to 24 timers, as more do not fit into
  1 KiB.
* A counter or timers of 32 bits, timers without a periodic mode, and a host
  that refuses the interrupt are handled, but QEMU has none of them.
* QEMU lowers the interrupt line when any timer's status is cleared, even if
  another one's is still set. So it does not show what the look 1 ms later is
  for. That was checked once with a driver changed so that nothing cleared the
  status.
* The test never finds a request waiting in the driver, because its kernel
  answers register accesses at once. The queue, and its end at an unbind, were
  checked once with a driver changed to answer later.
* Suspend and resume are only acknowledged.
