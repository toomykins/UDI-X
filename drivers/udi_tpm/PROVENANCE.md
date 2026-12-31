# udi_tpm

A driver for a Trusted Platform Module with memory-mapped registers: the FIFO
interface of TPM 1.2 and 2.0, also called TIS, and the CRB interface of TPM
2.0. [`tpm_core.c`](tpm_core.c) has the protocols and is shared with
`udi_tpm_i2c`. [`tpm.c`](tpm.c) has the bus side.

## Sources

The code is original. The facts come from

* the TCG PC Client Platform TPM Profile Specification for TPM 2.0 (PTP),
  version 1.05 revision 14: registers, states, timeouts and aborts,
* the TCG PC Client TPM Interface Specification (TIS), version 1.3, for TPM 1.2,
* QEMU's `hw/tpm` and Linux 6.17's `drivers/char/tpm`, for hardware facts and
  for what the models do.

No Linux or QEMU code was copied.

## Interface

One `udi_gio` child with the operations in [`tpm_gio.h`](tpm_gio.h), a draft,
version 0.9: run a command, and cancel the one that is running. The driver looks
at nothing but the length of commands and responses.

Open question: whether a TPM deserves its own metalanguage. `udi_gio` with two
custom operations was enough.

**The client can send every command that the TPM allows at locality 0**, such as
clearing it. A host must not pass this child on to applications without a
filter.

## Behaviour

* Locality 0 only. The driver takes it for its commands and gives it back when
  nothing is waiting, so firmware can use the TPM in between.
* Which interface it is comes from the interface identifier register. The family
  comes from the interface capability of a FIFO. A CRB is always TPM 2.0.
* A FIFO tells by interrupt that a response is there, if the host has an interrupt
  for the device. Otherwise the driver polls, at first after 1 ms, later every 32 ms.
  It also looks every 500 ms if interrupts work, and goes back to polling, with a
  message, when one is missing. A CRB is always polled.
* The driver does not choose the interrupt: it leaves the vector and the polarity as
  the firmware has set them.
* A command that is cancelled or exceeds its time limit gets the TPM's cancel
  request, and 2 seconds later a FIFO's abort. A TPM 1.2 has only the abort, which
  gives no response. If the TPM ignores that for 2 seconds too, this request and all
  that wait fail. The next one tries again.
* A cancel request is taken back when the command has ended. The profile warns that a TPM
  may otherwise cancel the next command too.
* Burst counts may be dynamic or static. The length in a response is checked before
  it is used.
* Unbind returns all requests with `UDI_STAT_TERMINATED`, cancels the running
  command, waits for that, gives back the locality and switches the interrupt off.
* The driver sends no command of its own: startup, self test and shutdown are the
  client's business, or the firmware's.

## Limits

* Only the 4 KiB of locality 0 are mapped. The buffer of a CRB has to be in there, at
  offset 0x80, as the PC profile demands. The driver refuses one with another offset
  but cannot see if it is in another page, for it does not know its physical address.
  TPMs in the firmware of a processor often have the buffer in RAM. They do not work.
* Commands and responses are limited to 4096 bytes, in a CRB to 3968.
* UDI 1.01 has no binding for devices from ACPI. A PC's TPM is matched with PCI vendor
  0x5043 and the number of its PnP ID, 0x0c31, as other PC devices here. The host has
  to know that there is one.

## Tested

QEMU 8.2.2 with swtpm 0.7.3 as the TPM, on

* `tpm-tis` and `tpm-crb` on `q35`, by the minikernel's groups
  [`tpm-tis`](../../host/minikernel/groups/tpm-tis/README.md) and
  [`tpm-crb`](../../host/minikernel/groups/tpm-crb/README.md),
* `tpm-tis-device` on the RV64 and AArch64 `virt` boards, by
  [`plat-tpm`](../../host/minikernel/groups/plat-tpm/README.md),
* `tpm-tis` and `tpm-crb` on `pc` without a CPU, with errors, by the qtest test
  `tests/qtest/tpm`.

Untested: real hardware, a TPM that works on a command for seconds, the abort of a FIFO
with TPM 2.0 after an ignored cancel that then succeeds, and TPM 1.2 with interface 1.2.
