# stellaris-gamepad

[`udi_gpio_keys`](../../../drivers/udi_gpio_keys/PROVENANCE.md) on the five buttons of
`lm3s6965evb`, behind [`udi_pl061`](../../../drivers/udi_pl061/PROVENANCE.md). The test presses
keys on QEMU's keyboard, which its `stellaris-gamepad` turns into levels on the pins.

    make check-qtest GROUP=stellaris-gamepad

* `buttons`: port E with the arrows as a direction pad and port F with select as Enter of a
  keyboard. 40 presses and releases, each within 12 ms, bouncing contacts, several buttons
  at a time, buttons that are held at bind, unbind and another bind.
* `slow-client`: a client that keeps the control blocks, a press that is lost by that,
  suspend and resume, unbind with an event out, and a pin that belongs to another device.
* `poll`: the port has no interrupt.
* `refused`: six ports without keys or with a wrong description.

`make check-qtest-faults GROUP=stellaris-gamepad` withholds the interrupts or presses another
button. Each run must fail.

After a reset QEMU's pins are low until each button was used once. The driver then reports
them as pressed, as they are.
