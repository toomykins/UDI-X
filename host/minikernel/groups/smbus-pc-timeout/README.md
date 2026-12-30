# smbus-pc-timeout

[`udi_i801`](../../../../drivers/udi_i801/PROVENANCE.md) built with a timeout
of one millisecond, on the PIIX4 of QEMU's `pc` board. The model reports a
transfer as busy when the status is read for the first time, so this driver
gives up on each one. That exercises the recovery, which
[`smbus-pc`](../smbus-pc/README.md) cannot reach.

Five requests in a row get `UDI_STAT_TIMEOUT`, not `UDI_STAT_BUSY`, and the
status register is clear after each. QEMU's trace shows START, KILL and KILL
off five times each. Then the driver unbinds.
