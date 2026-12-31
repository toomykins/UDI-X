# udi_sunxi_sysreg

A driver for register blocks of Allwinner's processors that serve the whole chip: the
H3's security ID fuses, the system control of the H3 and the R40, and the H3's CPU
configuration.

## Sources

The code is original. The queue of requests is `../common/gio/gio_children.c`. The hardware
facts come from

* "Allwinner H3 Datasheet", V1.2, chapters "System Control", "CPU Configuration" and
  "Security ID",
* "R40 User Manual", Allwinner, V1.0, chapter "System Control",
* Linux's `sunxi_sid.c`, for how a fuse is read and that it can take 250 ms, and
  `platsmp.c`, for the entry address of the CPUs,
* QEMU 8.2.2's `allwinner-sid.c`, `allwinner-h3-sysctrl.c`, `allwinner-cpucfg.c` and
  `allwinner-sramc.c`, for what the models do. The lock of the R40's version register is
  known only from there.

No Linux or QEMU code was copied. Linux has no name for the H3's CPU configuration. The
one here, `allwinner,sun8i-h3-cpucfg`, follows that of the A83T.

## Interface

One `udi_gio` child for each device, with the operations in
[`sunxi_sysreg_gio.h`](sunxi_sysreg_gio.h), a draft of version 0.9. Fuses are read as bytes.
The other blocks have a list of registers that can be read, and of bits that can be changed.

Open question: fuses and shared registers may deserve operations that all their drivers
share, as the timers have.

## Behaviour

* Binding reads one register and writes none. Unbinding writes none.
* The CPU configuration can only be read. Its registers reset and start CPUs, and a
  mistake there stops the machine.
* A change of a register is one PIO transaction, so two requests do not mix.
* The R40's version register shows its value only while bit 15 is set. The driver
  puts the bit back.
* The fuses are asked for 100 us at a time and then every millisecond. After 250 times the
  request fails. A client that leaves does not wait for that.
* Registers beyond the node's register set are refused. In Linux's device tree the R40's
  ends before the entry address of the CPUs.

## Limits

* Never run on hardware. The reading of the R40's version relies on the model alone.
* The fuses can be read and not programmed.
* QEMU's fuses have 16 bytes. Its R40 has no register for SRAM C1, so that one is only shown
  to be in the list. Its registers have no effect, apart from the CPU configuration's.
* Not offered: the R40's NMI registers, which are another device's, and the CPU
  configuration's debug registers and counter, which the model lacks.
* Not tested: a second client, which is refused, a queue that is full, and a platform bus
  that refuses the bind.

The test is [`tests/qtest/sunxi-misc`](../../tests/qtest/sunxi-misc/README.md).
