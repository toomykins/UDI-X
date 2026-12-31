# syscon-power

[`udi_syscon_power`](../../../drivers/udi_syscon_power/PROVENANCE.md) on QEMU's
`virt-ctrl` of m68k `virt`, and on `riscv.sifive.test` of RISC-V `virt` and OpenRISC
`virt`. QMP events tell what became of the machine. QEMU is told to pause at a
shutdown, and the driver runs outside the machine. So the test also sees what the driver does if
nothing ends.

    make check-qtest GROUP=syscon-power

* `virt-ctrl`, `finisher`, `finisher-be`: reset, power off and fail give `RESET`
  with `guest-reset`, `SHUTDOWN` with `guest-shutdown` and `SHUTDOWN` with
  `guest-panic`, one event each. After a second the driver answers that the machine still
  runs. Binding causes none. `finisher-be` has big-endian registers.
* `virt-ctrl` also: a second request is refused while one is open, and an unbind ends the
  open one, before or after its register write.
* `codes`: five failure codes are in the upper half of the word, from QEMU's trace. The
  description is that of an older finisher, and a reset is refused.
* `refused`: too few registers, a missing feature bit, and all ones.

`make check-qtest-faults GROUP=syscon-power` asks for another operation or code, and
leaves the feature bit alone. Each run must fail.

m68k `virt` has no device tree: the name "qemu,virt-ctrl" is ours. OpenRISC `virt` calls
its device only "syscon", which says nothing about the register, so the test names it.
QEMU's exit status is not checked: the host needs it to be 0.
