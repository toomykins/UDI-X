# udi_gpio_keys

Keys and buttons that hang on the pins of a GPIO controller, as one input device. It was
written for the direction pad and the select button of the Stellaris LM3S6965 evaluation
board and has nothing of that board in it.

## Sources

The code is original. The interfaces are this project's own. The wiring of the board and
the behaviour of its model are from QEMU's `hw/arm/stellaris.c` and
`hw/input/stellaris_gamepad.c`, read for facts. No QEMU or Linux code was copied. The usage
numbers are from the "HID Usage Tables" of the USB Implementers Forum.

## Interface

* Parent: a `udi_gio` child with the operations of
  [`gpio_gio.h`](../common/gpio/gpio_gio.h). If the controller also has
  `PL061_GIO_OP_SET_EDGES` of [`pl061_gio.h`](../udi_pl061/pl061_gio.h), nothing is polled.
* Child: a provider of the `udi_x_input` 0x091 draft. A key of HID page 7 makes it a
  keyboard, any other a game controller.
* The host describes the keys on the controller's node, up to 16, as strings
  `^gpio_key0`, `^gpio_key1` and so on: `<pin>,<page>,<usage>` in hexadecimal, and then

  | Word | Meaning |
  | --- | --- |
  | `,low` | the key pulls its pin low |
  | `,up` or `,down` | switch on that resistor in the controller |

  `0,1,90,low` is "up" on a direction pad on pin 0. One wrong entry, or none at all, and
  the driver does not bind.

## Behaviour

* The pins become inputs. After an edge the driver waits 5 ms for the contacts to settle
  and then reads all pins. Without edges it reads them every 10 ms.
* Keys that change together are one frame, releases first. What is held when the client
  binds is reported as pressed.
* If the client keeps all four control blocks, only the state at the end is reported. If
  a change was undone meanwhile, the next frame has `UDI_X_INPUT_DROPPED`.
* `RESUME` sets the pins up again and reports with `UDI_X_INPUT_STATE_LOST`.

## Limits and open questions

* Never run on hardware.
* The driver matches every child with `gio_type` "gpio" and gives way when it finds no
  description. A controller has one client only, so its other pins cannot be used
  meanwhile. Both need a way to hand out single pins, which `gpio_gio.h` does not have.
* `SET_EDGES` should move from `pl061_gio.h` to `gpio_gio.h`.
* The controller is not asked to wake the system.

## Tests

`make check-qtest GROUP=stellaris-gamepad` with QEMU 8.2.2, device `stellaris-gamepad` on
`lm3s6965evb`. See the [test](../../tests/qtest/stellaris-gamepad/README.md).
