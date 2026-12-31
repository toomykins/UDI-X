# udi_adb provenance

The 6522 VIA of a Macintosh and what is behind its shift register: the Apple
Desktop Bus with keyboards and mice (`udi_x_input`), the clock (`udi_x_rtc`), and
power control or parameter RAM (`udi_gio`). One instance per VIA.

| `compatible` | Behind it |
|---|---|
| `via-cuda` | Cuda: ADB, clock, off and reset |
| `via-pmu` | PMU: ADB if it has one, clock, off and reset |
| `apple,quadra800-via1` | The ADB transceiver of the Macintosh II, the clock chip with 256 bytes of parameter RAM |
| `apple,quadra800-via2` | One output that switches the machine off |

The first two names are those of Apple's device trees. A Quadra has no device tree,
so the other two are this package's own.

## Origin of the code

Original code of this project, BSD-3-Clause. The `udi_gio` child uses
[`drivers/common/gio`](../common/gio/gio_children.h), and the power operations are
those of [`udi_syscon_power`](../udi_syscon_power/syscon_power_gio.h).

## Hardware facts

No manual of Apple was at hand. The facts come from these, read for registers,
line levels, command codes and the order of the handshakes. No code was taken.

* Linux 6.17.7 (GPL): `drivers/macintosh/via-cuda.c`, `via-pmu.c`, `via-macii.c`,
  `adb.c`, `adbhid.c`, `include/uapi/linux/adb.h`, `cuda.h`.
* QEMU (GPL and LGPL), for the behaviour of the models: `hw/misc/mos6522.c`,
  `mac_via.c`, `macio/{cuda,pmu,macio,gpio}.c`, `hw/input/adb*.c`,
  `hw/ppc/mac_{old,new}world.c`, `hw/m68k/q800*.c`. These sources are of another
  version than the QEMU tested. The tests decide.
* USB HID Usage Tables for the usages of the keys.

Where Linux and the models differ, the driver takes both, for example ADB replies
with and without the command in front.

## Behaviour

* At the bind the controller is brought to a known state and the bus is reset. A
  Talk to each address finds the devices. Several at one address are moved to 8
  to 15 one by one. Up to six keyboards and mice become children. They are found
  only then. What is plugged in later is not.
* Every byte comes by interrupt, and every wait has a limit. If a request gets no
  answer in time, the driver first enables the interrupt again, as it may have
  been lost, and waits once more. Then the request fails, the controller is
  synchronised, and the next one tries again.
* The PMU gets an ADB command only after its messages are fetched. QEMU's has one
  buffer for polled data and answers, so a waiting key would be lost.
* The clock counts seconds since 1904 in 32 bits. Dates from 1984 to 2039 are
  accepted. An earlier time is reported as invalid. After it is set, the clock is
  read back, and a clock that did not take the time is an error.
* Written parameter RAM is read back too.
* SUSPEND stops the polling and holds requests. RESUME sets the bus up from the
  reset on, tells clients STATE_LOST and brings the LEDs back. An unbind meanwhile
  ends the held requests as terminated.

## Tested

QEMU 8.2.2, `make check-qtest GROUP=adb` and `GROUP=adb-many`, on `g3beige`,
`mac99` with `via=cuda`, `via=pmu` and `via=pmu-adb`, the 64-bit `mac99`, and
`q800`. The [README](../../tests/qtest/adb/README.md) lists the checks and what
the models leave out. No real Macintosh has run this driver.

## Limits

* **The PMU's own interrupt has to be delivered as an edge.** Only a command to
  the PMU ends it, and interrupt preprocessing cannot do that. On a bus that
  delivers it as a level it would never stop.
* If Cuda and the host begin a transfer at the same instant, the driver yields to
  Cuda. No test reaches this, nor a polled packet between a request and its reply,
  nor a packet that does not end.
* The VIA is found by the address in the platform attributes. The driver does not
  look for it in the mac-io chip.
* An absent VIA2 is not noticed. Nothing in it says that it is there.
* Of VIA2 only the power output is used. It also collects interrupts of NuBus slots,
  SCSI and sound, which belongs in an interrupt controller driver. The timers
  of all VIAs are left alone.
* Relative mice in the classic protocol, with two buttons. No tablets, no
  extended mouse protocol, no other ADB devices.
* Cuda and PMU have more: parameter RAM, I2C, battery, backlight, wake-up
  timers. None of it is used.
* Clock and parameter RAM of the Quadra are one access per byte of about 0.1 ms.

## Open questions

* There is no metalanguage for non-volatile memory or power control, so both are
  `udi_gio` children, "nvram" with plain reads and writes and "power" as in
  `udi_syscon_power`. That is a draft convention.
* The power key is reported as System Power Down, usage 0x81 of page 1. Caps Lock
  is reported as the keyboard sends it. The lock of the original mechanical key
  is not hidden.
