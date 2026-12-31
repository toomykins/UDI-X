# pvpanic

QEMU's `pvpanic-pci` through [`udi_pvpanic`](../../../../drivers/udi_pvpanic/PROVENANCE.md),
on x86-64, RV64 and AArch64.

`make check-pvpanic` boots three times. The first boot has three devices with
different sets of events: panicked and crash loaded (the default of QEMU 8.2),
crash loaded only, and all three.
[`drive.py`](drive.py) follows QEMU's events through QMP. They do not name the
device, so [`run.sh`](run.sh) also compares QEMU's trace of all register
writes, with address and value, with the expected list. The guest has nine
checks:

* The driver reports each device's events. `drive.py` reads the same values
  from the registers.
* Crash loaded, from two devices, arrives as `GUEST_CRASHLOADED`.
* Panicked, from two devices, arrives as `GUEST_PANICKED`.
* Thirteen bad requests are refused: events that the device does not take,
  none or two at once, wrong lengths, unknown operations. None causes an event
  or a register write.
* With `panic=pause`, QEMU stops the machine as `guest-panicked` inside the
  register write. After `cont` the request completes.
* A shutdown event reaches the register. QEMU 8.2 logs it as unknown. QEMU 9.1
  and later would end the machine, so there the guest prints `SKIP`. No such
  QEMU has run this test.
* Twelve requests at once arrive completely and in order.
* The driver is unloaded and bound again twice, with the same heap in use after
  both. That writes nothing to the registers.
* Two requests before an unbind succeed and two after it are terminated. The
  host has seen exactly the two. The other devices still work, then they are
  unbound too.

In the `none` and `absent` boots the register reads 00 and ff. The driver must
refuse the device and write nothing. It is loaded three times, and the last
refusal must not leave more heap in use than the one before.

The device has no interrupt. The panic action `shutdown`, QEMU's default, is
not tested, as it ends QEMU before the guest can report.

`MK_MACHINE=q35 make check-group GROUP=pvpanic` runs it on the q35 board.
