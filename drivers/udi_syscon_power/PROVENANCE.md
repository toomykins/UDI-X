# udi_syscon_power

A driver for the register that switches an emulated machine off or resets it:

| Device | `compatible` | Where |
|---|---|---|
| SiFive's test finisher | `sifive,test1`, `sifive,test0` | QEMU's RISC-V `virt`, OpenRISC `virt` |
| `virt-ctrl` | `qemu,virt-ctrl` | QEMU's m68k `virt` |

## Sources

The code is original. Its frame, from bind to unbind, follows `udi_bcm2835_gpio`, by the
same authors. The hardware facts come from

* QEMU's `docs/specs/virt-ctlr.rst`, and `sifive_test.c` and `virt_ctrl.c` of QEMU 9.2,
* the device tree that QEMU 8.2.2 generates for RISC-V `virt`,
* Linux 6.17's `syscon-poweroff.c` and `arch/m68k/virt/config.c`, for how the devices are
  described and used.

No Linux or QEMU code was copied.

m68k `virt` has a boot record with the address instead of a device tree. The name
`qemu,virt-ctrl` is ours, after the name of QEMU's model.

## Interface

One `udi_gio` child with the operations in [`syscon_power_gio.h`](syscon_power_gio.h),
a draft of version 0.9.

Open questions:

* Whether power-off and reset deserve an interface for all such devices.
  `udi_bcm2835_wdt` has operations of its own, and boards do the same with a GPIO
  (`udi_pl061`) or an embedded controller.
* The device tree describes this with nodes "syscon-poweroff" and "syscon-reboot", which
  point to any register of any "syscon". The platform bus does not pass
  that on, so the driver knows the two devices instead. OpenRISC `virt` names
  its device only "syscon" and is not matched.

## Behaviour

* A request writes one word and waits for the end. After a second it is answered with
  `UDI_STAT_NOT_RESPONDING`.
* Binding reads one register and writes none. `virt-ctrl` must have its feature bit.
  The finisher has nothing to read, so only a register of all ones is refused.
* Registers are little-endian unless the node says `big-endian`.
* Unbind ends an open request with `UDI_STAT_TERMINATED`. A written register cannot be taken
  back.

## Tests

With QEMU 8.2.2:

* `make check-syscon-power-rv64`: RISC-V `virt`. See the
  [group](../../host/minikernel/groups/syscon-power/README.md).
* `make check-qtest GROUP=syscon-power`: m68k, RISC-V and OpenRISC `virt`. See the
  [test](../../tests/qtest/syscon-power/README.md).

## Limits

* The devices exist in emulators. The finisher of SiFive's chips was not tried.
* The exit status that a failure code gives QEMU is not checked, only the word written.
* Not tested: a register access that fails, a second client, which is refused, and a
  platform bus that refuses the bind.
