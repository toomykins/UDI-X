# plat-tpm

QEMU's `tpm-tis-device` on the RV64 and AArch64 `virt` boards, through
[`udi_tpm`](../../../../drivers/udi_tpm/PROVENANCE.md). The device tree describes it as
`tcg,tpm-tis-mmio` on the platform bus.

    make check-group-rv64 GROUP=plat-tpm
    make check-group-arm64 GROUP=plat-tpm

The test is that of [`tpm-tis`](../tpm-tis/README.md) with two differences. There is no
firmware, so the guest checks that the TPM refuses to work before its startup and then
starts it. The device tree gives no interrupt, so the driver polls.

The `tpm12` boot uses a TPM 1.2. The `altered` boot shows that the test can fail.
