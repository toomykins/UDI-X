# tpm

[`udi_tpm`](../../../drivers/udi_tpm/PROVENANCE.md) with QEMU's `tpm-tis` and `tpm-crb` on
`pc` (cases `tis` and `crb`), and
[`udi_tpm_i2c`](../../../drivers/udi_tpm_i2c/PROVENANCE.md) with `tpm-tis-i2c` on bus 15 of
`ast2600-evb` (`i2c`). The TPM is `swtpm`, which has to be installed, behind the
[backend](../../../host/minikernel/groups/common/tpm_backend.py) of the minikernel's
groups. Those test the first two in a running kernel. This test adds errors, the
sanitizers and the I2C bus.

    make check-qtest GROUP=tpm

* **commands**: startup, self test, random numbers, a digest of 1000 bytes, a response of
  459 bytes, PCR 16 read, extended and read again. Values are compared with constants from
  Python's `hashlib`, with the copy at the backend, and with the TPM's direct answer.
* **requests**: bad ones, the queue, a cancelled command, a time limit, and a TPM that
  hangs and comes back.
* **accesses** (case `traced`): in QEMU's own trace of the FIFO interface no access is
  longer than its register, and each cancel request is taken back before the next command.
* **wrong registers**, injected: responses with impossible lengths, or longer or shorter
  than they say, a TPM that wants more or less than the command, that is busy with
  another locality, never gets ready, reports a fatal error or is gone. After each the next
  command is good. Commands and responses with a static burst count, which QEMU does not
  have.
* **I2C**: a transfer that is refused is repeated, and wrong checksums of a command and of a
  response are noticed.
* **unbind** during a command: first of the client alone, where the driver has to cancel the
  command, then of the driver. Bound again, it works.
* **bind** is refused with unknown interface, vendor or buffer, at an address where nothing
  is (`empty`), and for a slave that does not answer after 50 tries (`absent`).

`make check-qtest-faults GROUP=tpm` changes a bit in a response or in the digest for the
PCR, and withholds the interrupts. Each run must fail.

The TPM works in real time while the clock of the test is virtual. So the test does not
measure how long a command takes, only the driver's own limits.
