# udi_versatile_sysreg

The system registers of Arm's development boards: IDs, LEDs, switches, flags, a counter,
clocks and voltages, card slot, reset and off.

| Compatible name | Block |
|---|---|
| `arm,versatile-sysreg` | Versatile |
| `arm,realview-eb-syscon`, `-pba8-`, `-pbx-` | RealView EB, PB-A8, PBX-A9 |
| `arm,vexpress-sysreg` | Versatile Express motherboard, with its configuration controller |
| `arm,core-module-integrator` | Integrator core module |
| `arm,integrator-cp-syscon` | Integrator/CP control registers |
| `arm,integrator-cp-debug` | Integrator LEDs and switches |

The last name is ours: the device trees call this block only "syscon".

## Sources

The code is original. The hardware facts come from

* Linux 6.17: `vexpress-sysreg.c`, `vexpress-config.c` and `vexpress-hwmon.c` for the
  registers, the configuration controller and its units, `arm-versatile-reboot.c` for the
  resets, `icst.c` and `clk-icst.c` for the oscillators, and the boards' device trees,
* QEMU 8.2.2: `hw/misc/arm_sysctl.c`, `hw/misc/arm_integrator_debug.c` and
  `hw/arm/integratorcp.c`.

The numbers of the video modes are from general knowledge of the board. Arm's manuals were
not at hand. No Linux or QEMU code was copied.

## Interface

One `udi_gio` child for each block, with the operations in [`sysreg_gio.h`](sysreg_gio.h), a
draft of version 0.9.

Open questions:

* The LEDs could be a GPIO controller (`gpio_gio.h`), and reset and off a child of type
  "power" (`syscon_power_gio.h`). Then a client would not need to know the board. The
  shared code for events (`gio_events.h`) takes one child so far.
* Clocks and voltages deserve an interface that other drivers of the same machine can
  use. There is none yet.

## Behaviour

* The bind only reads. It asks for an ID, and where there is a counter, that it moves. The
  LEDs stay as the firmware left them.
* A number that a daughterboard does not have is `UDI_STAT_NOT_UNDERSTOOD`: the
  configuration controller reports an error. It has 0.5 s to answer.
* Voltages are only read. A wrong one can destroy a board.
* The oscillators of Versatile and RealView are only read, since the effect of a write
  could not be tested. Of the core module only the auxiliary one is set, with a VCO of up to
  200 MHz.
* The registers stay locked but for the moment of a write.
* An unbind waits for a reset or off that has not ended the machine, a second at most.
* The PL110's register on Versatile, `SYS_CLCD`, belongs to `udi_pl11x`.

## Tests

`make check-qtest GROUP=arm-sysreg` with QEMU 8.2.2: `vexpress-a9`, `versatilepb`,
`realview-eb`, `realview-pb-a8`, `realview-pbx-a9` and `integratorcp`. See the
[test](../../tests/qtest/arm-sysreg/README.md).

## Limits

* Never run on hardware, and not checked against Arm's documents.
* The RealView EB ignores its reset in QEMU, so that sequence was never seen to work.
* The core module's voltage registers and its interrupt controller are left alone.
* Whether a card is in the slot of an Integrator/CP is in its secondary interrupt controller,
  not here. The driver only knows when one is put in.
