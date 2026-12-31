# pl061

[`udi_pl061`](../../../../drivers/udi_pl061/PROVENANCE.md) on QEMU's AArch64
`virt` board, whose GPIO controllers are in the device tree. QEMU models
`pl061`, `gpio-key` behind pin 3 of the ordinary one and `gpio-pwr` behind pins
0 and 1 of the secure one. `make check-pl061-arm64` boots twice.

The plain boot has five checks in the guest:

* The driver binds to `pl061@9030000` and reports eight pins.
* Four patterns chosen by the host go to the seven pins without a button. The
  host reads the data and direction registers after each.
* The host presses the power button twice, with QMP's `system_powerdown`. Each
  press is an event for pin 3 and so is the release, 100 ms later. The four
  events took four interrupts.
* Pin 8 and pull resistors are refused and change no register.
* An unbind overtakes twelve requests. All end, the interrupts are off, and the
  pins are as the answers say.

The variant `secure` uses `-M virt,secure=on`. The kernel stays in the secure
world, the only one that sees `pl061@90b0000`. The machine starts three times,
and the host watches with QMP:

* The driver raises pin 0: event `SHUTDOWN` with the reason `guest-shutdown`.
  The host has QEMU pause there, and resets the machine.
* The driver raises pin 1: event `RESET` with the reason `guest-reset`. The kernel
  starts again by that reset.
* The last start checks both controllers next to each other, a refused pin and the
  unbind. The secure one's registers are as at first.

The machine must not end before the pin is raised. If it goes on after that, the
guest fails. With pins 0 and 1 exchanged in the test the variant fails, and so
does the plain boot if the driver writes a wrong level.

More of the driver, and the Stellaris variant, is in the
[qtest test](../../../../tests/qtest/pl061/README.md).
