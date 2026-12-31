# udi_tpm_i2c

A driver for a TPM on an I2C bus with the register interface of the TCG. The
protocol, the queue and the `udi_gio` child are those of
[`udi_tpm`](../udi_tpm/PROVENANCE.md), with [`tpm_core.c`](../udi_tpm/tpm_core.c) compiled
in. What that document says about the interface, its use and its behaviour is true here
as well. [`tpm_i2c.c`](tpm_i2c.c) has the registers over I2C.

## Sources

The code is original. The facts come from

* the TCG PC Client Platform TPM Profile Specification for TPM 2.0, version 1.05
  revision 14, chapter 8: registers, transfers, guard time and checksum,
* Linux 6.17's `tpm_tis_i2c.c`, for the names of two chips in device trees,
* QEMU's `hw/tpm/tpm_tis_i2c.c`, for what the model does.

No Linux or QEMU code was copied.

## Behaviour

* The driver is a client of [`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md) and shares the
  bus with others. That a slave is described by the host, as
  `tcg,tpm-tis-i2c@2e`, is a draft convention, see
  [`i2c_slave.h`](../common/i2c/i2c_slave.h).
* A transfer that the TPM refuses is repeated after 2 ms, up to 50 times in all. The
  profile says that a TPM forgets the bytes of a refused transfer.
* Until the TPM says that it needs no guard time, and after that if it does, the driver
  waits a millisecond between two transfers. It can need up to 255 microseconds.
* The TPM's checksum of each command is compared before the command is run, and that of
  each response before it is passed on. A TPM that does not keep the enable bit is
  used without.
* There is no interrupt. The driver polls as `udi_tpm` does, every 32 ms at most.
* Up to 256 bytes go in a transfer, or what the controller can do.

## Limits

* Only TPMs with the TCG's interface, type 2. Older chips such as the SLB 9635 and
  9645 have interfaces of their own.
* The address is never changed.

## Tested

QEMU 8.2.2's `tpm-tis-i2c` on bus 15 of `ast2600-evb` with swtpm 0.7.3 and without a CPU,
by the qtest test [`tpm`](../../tests/qtest/tpm/README.md).

Untested: the SLB 9673, the NPCT75x and all other real chips, TPM 1.2, a TPM that needs
guard time after the driver has read its capabilities, and one without checksums.
QEMU's model never refuses a transfer. The test makes the controller say so.
