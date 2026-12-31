# syscon-power

[`udi_syscon_power`](../../../../drivers/udi_syscon_power/PROVENANCE.md) on the
test finisher of QEMU's RISC-V `virt` board (`riscv.sifive.test`), from the device
tree. `make check-syscon-power-rv64` runs QEMU once and starts the machine
four times:

* "power off", "reset" and "fail" each end one of the first three. The host sees
  the QMP events `SHUTDOWN` with the reason `guest-shutdown`, `RESET` with
  `guest-reset` and `SHUTDOWN` with `guest-panic`. QEMU pauses at a shutdown,
  and the host resets the machine. The reset by the driver starts the kernel by itself.
* The last one checks that malformed requests are refused, and the unbind. The
  host confirms that none of this ended the machine.

If an operation does not end the machine, the guest fails. With "power off" and
"reset" exchanged in the driver the test fails.

The kernel uses the same register for its own exit, at the very end.

Only RV64 `virt` has the device. The [qtest test](../../../../tests/qtest/syscon-power/README.md)
covers `virt-ctrl`, the exit codes, a big-endian board, and what the driver does when
the machine goes on.
