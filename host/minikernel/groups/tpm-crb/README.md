# tpm-crb

QEMU's `tpm-crb` at 0xFED40000 of a `q35`, through
[`udi_tpm`](../../../../drivers/udi_tpm/PROVENANCE.md). The test is that of
[`tpm-tis`](../tpm-tis/README.md), without the interrupts, which the model does not
have, and without a TPM 1.2, which has no such interface.

    make check-group GROUP=tpm-crb

The `altered` boot shows that the test can fail.
