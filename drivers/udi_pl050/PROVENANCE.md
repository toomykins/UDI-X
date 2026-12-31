# udi_pl050 provenance

A `udi_x_input` provider for a keyboard or mouse on the ARM PrimeCell PS2
Keyboard/Mouse Interface (PL050, "KMI"), device tree `arm,pl050`. Each port is an
instance of its own.

## Origin of the code

Original code of this project, BSD-3-Clause. Scan codes, packets and events are in
[`drivers/common/ps2`](../common/ps2/ps2.h), taken from
[`udi_i8042`](../udi_i8042/PROVENANCE.md) by the same authors, whose notes name the
keyboard and mouse specifications. `udi_i8042` still has its own copy.
Its bridge and provider skeletons were the model for this driver. The command
engine, set-up, interrupt handling and unbind are new.

## Hardware facts

* ARM PrimeCell PS2 Keyboard/Mouse Interface (PL050) Technical Reference Manual,
  ARM DDI 0143C: the registers, that reserved bits are unpredictable, the divided
  clock of 6.0 to 8.533 MHz, and that a device answers within 16 ms.
* Linux 6.17.7 (GPL, read for facts): `drivers/input/serio/ambakmi.c` for the
  PrimeCell ID, which the manual does not list, and the device trees of the
  Versatile and Versatile Express boards for addresses, interrupts and clocks.
* QEMU `hw/input/pl050.c` and `ps2.c` (GPL and MIT, read for the behaviour of the
  models).

## Behaviour

* All bytes come by interrupt. If the event control blocks run out, the byte stays
  in the port and the interrupt is off until there are some.
* RESET and IDENTIFY tell a keyboard from a mouse. RESET comes after another
  command, as a device that waits for an argument takes RESET for it. QEMU does.
* A command without an answer, or with RESEND, is sent up to three times from its
  first byte.
* The received parity is not checked. The manual says that RXPARITY is the odd
  parity bit on the line. QEMU 8.2.2 shows its inverse.
* A port without a device is not bound, so a keyboard has to be there at that
  time. A later replacement of the same kind is recognised by its greeting.

## Tested

`make check-qtest GROUP=pl050`, QEMU 8.2.2, on `versatilepb` and `vexpress-a9`. The
[README](../../tests/qtest/pl050/README.md) lists the checks and what the model
leaves out. SUSPEND and RESUME, and running out of interrupt event control blocks,
were tried by hand with a changed driver: the state came back, and no byte was
lost. No real board has run this driver.

## Limits

* Scan code set 2, and mice with three buttons and a wheel. No fourth and fifth
  button, horizontal wheel or touchpad modes.
* The transmit interrupt and "no line control bit" mode are not used.
* The clocks and the supply of the port must be on. The clock rate is taken
  from `plat_clock_frequency`. Without it, the divisor of the firmware stays.
* 32-bit register access only.
