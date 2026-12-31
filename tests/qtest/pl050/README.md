# pl050

[`udi_pl050`](../../../drivers/udi_pl050/PROVENANCE.md) with the PS/2 keyboard and
the PS/2 mouse of `versatilepb` and `vexpress-a9`. QMP presses keys and moves
the mouse, the test compares what the input client receives.

    make check-qtest GROUP=pl050

* Two equal ports are bound, and the driver finds out which has the keyboard.
  The clock divisor and the interrupt enables are right.
* 122 keys report the usage that the HID tables give their name, down and up.
  Pause, ten keys at once, repeats and a burst of five keys are checked too.
* Motion in all directions arrives unchanged, also when it needs several packets.
  So do three buttons and the wheel, with one interrupt per byte.
* A client that keeps the events gets no more than there are control blocks.
  Afterwards it gets the changes in one batch that says DROPPED, no key is stuck
  and no motion is lost.
* The trace of the model shows that all settings of the LEDs reach the
  keyboard. Nine requests at once are done in order and a tenth is refused.
* Injected register values cause RESEND, a lost answer, no answer at all and a
  transmitter that is stuck. The request is repeated or fails in time.
* A keyboard and a mouse that restart are set up again, with their LEDs and wheel.
* Unbinding returns the requests and events under way and turns the ports off.
  Bound again, both work.
* The driver refuses a port without a device, with one that fails its
  self-test, with a transmitter that is stuck, and another PrimeCell. The other
  port is not affected.

`make check-qtest-faults GROUP=pl050` presses another key, moves the mouse one step
more, sets another LED, lets a missing keyboard answer and withholds the
interrupts. Each run must fail.

The case `aarch64` is `versatilepb` in `qemu-system-aarch64`.

The model has no serial line, so there is no parity or framing error, no busy
state and no clock. The transmit interrupt, which the driver does not use, is
not modelled either. The test client replaces the usual `input` client, as it
also sets LEDs. SUSPEND and RESUME are not tested, because the host cannot send them.
