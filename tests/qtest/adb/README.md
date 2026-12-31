# adb

[`udi_adb`](../../../drivers/udi_adb/PROVENANCE.md) with the Cuda of `g3beige` and
`mac99,via=cuda`, the PMU of `mac99` with and without ADB, and the two VIAs of
`q800`. QMP presses keys, moves the mouse and tells how the machine ended. The
traces of the models show what arrived at the keyboard.

    make check-qtest GROUP=adb

| Case | What |
|---|---|
| `cuda-g3beige`, `cuda-mac99`, `pmu-mac99`, `pmu-ppc64`, `q800` | 104 keys report the usage that the HID tables give their name, down and up. Ten keys at once, eight changes in a burst, 40 changes in one frame of several events. Motion in all directions, in several packets, two buttons. A client that keeps the events gets the rest in one batch that says DROPPED. The clock starts at QEMU's `-rtc base` and runs. It is set, also around leap days, and refuses dates that do not exist (not `q800`). Unbind with a key down, events kept, and requests for LEDs and clock under way. Bound again, all works |
| `pmu-no-adb` | The PMU of `via=pmu` does not answer ADB commands. The clock is there and no keyboard |
| `*-leds` | All settings of the LEDs reach the keyboard, and no bits of others. Eight requests at once are done in order and a ninth is refused. Other requests are refused |
| `*-power`, `*-reset` | QEMU reports the shutdown or reset with the guest as its reason. Malformed requests do nothing. If the machine goes on, the request ends after a second |
| `q800-pram` | The parameter RAM reads as its file. Writes arrive in the file and change nothing else. Requests past the end are refused. Clock and keyboard are used meanwhile. Unbind with a read and a write waiting |
| `q800-both` | Both VIAs are bound at once |
| `*-suspend` | Nothing is reported and requests wait. RESUME releases the key that was down and does the requests. Unbind while suspended, with a request for the LEDs, the clock, and power or parameter RAM each held, one of them begun |
| `*-trouble` | A key waits in the controller when a request begins, its interrupt not taken yet, or taken and not yet seen by the driver: both arrive. The interrupt is switched off behind the driver, no interrupt arrives, and, with Cuda and PMU, all lines read low or high. Requests end in time and all works again afterwards. Unbind while the controller is dead |
| `*-absent`, `small`, `pmu-one-line` | The driver refuses an address where nothing is, too few registers, and a PMU without its second interrupt |

`make check-qtest-faults GROUP=adb` presses another key, moves the mouse one step
more, expects another day, sets another LED, resets instead of switching off,
changes a bit of the parameter RAM, does not suspend, leaves the lines stuck
and withholds the interrupts. Each run must fail.

[`adb-many`](../adb-many/README.md) has several keyboards and mice on one bus.

## What the models leave out

* `q800` ignores writes to the seconds of the clock. The case `q800-pram` checks
  that the driver reports this. That a Quadra's clock can be set is not tested.
* `q800` has a mouse and keyboard that answer the transceiver by themselves also
  while suspended. The driver drops what they say.
* Cuda and the host never pull their lines at the same instant, as a QEMU without a
  CPU does one thing at a time. The driver's branch for that is not reached.
* Cuda's model does not poll during a request, and all its packets end.
* The reset takes away the address of the mac-io chip and leaves its interrupt
  line high. The test takes away the one interrupt that nobody claims then, and
  allows the model's complaints about the address.
* One Command key only, and Help, Print Screen and Pause are the keys Insert, F13
  and F15 of the same codes.
* No interrupt is shared.
