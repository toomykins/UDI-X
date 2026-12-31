# tpm-tis

QEMU's `tpm-tis` at 0xFED40000 of a `q35`, through
[`udi_tpm`](../../../../drivers/udi_tpm/PROVENANCE.md), with IRQ 5. The TPM itself is
`swtpm`, a program on the host, which has to be installed. Its state is new for each
boot and in the run's directory.

    make check-group GROUP=tpm-tis

[`common/tpm_backend.py`](../common/tpm_backend.py) sits between QEMU and `swtpm`. It
keeps a copy of all commands and responses, can hold a response back or change it, and
sends commands of its own. No key or password is involved. Only PCR 16 is changed,
which is there for tests.

The checks are in [`common/tpm_test.c`](../common/tpm_test.c), and the host's half in
[`common/tpm.py`](../common/tpm.py):

* SeaBIOS has started the TPM: a second startup is refused. The full self test passes.
* Random numbers differ each time. Commands and responses are the ones that passed at
  the TPM, by length and CRC-32.
* PCR 16 is read, extended twice and read again. The host computes the values, and asks
  the TPM for them without QEMU.
* Digests of 0 to 1024 bytes are those that the host computes. A response has more than
  400 bytes.
* Bad requests are refused and do not reach the TPM. An error code of the TPM is passed
  on.
* With a response held back, eight requests wait and one more is refused. Each gets its
  own response.
* A command is cancelled and the next one is not. A time limit is kept. A TPM that
  ignores the cancellation is given up, and works again when it has come back.
* The driver is unbound during a command, with two more in the queue. All come back as
  terminated, the TPM is told to cancel, and locality and interrupt are given back.
* There was an interrupt for each command.

The `tpm12` boot does the same with a TPM 1.2. Two boots show that the test can fail, and
the guest must report exactly one failure. In `wrongirq` the TPM uses another line than
the declared one. In `altered` one bit of a PCR differs on its way to the guest.
