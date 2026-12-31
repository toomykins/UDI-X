# edu

QEMU's teaching device through [`udi_edu`](../../../../drivers/udi_edu/PROVENANCE.md),
on x86-64, RV64 and AArch64. This is the example for new groups.

`make check-edu` boots twice. The first boot has eleven checks:

* edu is function 1 of a slot. Function 0 has an I/O BAR, which the guest
  reads. Function 2 has a 128 MiB 64-bit BAR, which it writes at both ends.
* The liveness register inverts. `drive.py` reads the register through QMP.
* Seven factorials match, with interrupts.
* 4096 bytes go to the device and come back by DMA, with interrupts.
  `drive.py` reads the transfer registers and compares the guest's RAM at
  the DMA address with the expected bytes.
* Transfers of 1 to 101 bytes change nothing next to them.
* Ranges outside the buffer, wrong lengths and unknown operations are
  refused and leave the buffer unchanged.
* Nine queued requests complete and the tenth gets `UDI_STAT_BUSY`.
* With INTx disabled in the PCI command register, a factorial and a
  transfer still finish, by the driver's timer.
* Interrupts work again afterwards.
* Unbind during a transfer returns three requests, waits for the device
  and frees the DMA page.
* Without a driver, the device raises a second interrupt bit while the first
  is handled. INTx stays up, so the kernel must take another interrupt, and
  none once both bits are gone. QEMU's PLIC does not see such a level again:
  `resample()` in `kernel/rv64/intr.c` does.

The `narrow` boot shows that the data comparison can fail. Its device drops
the upper address bits, so DMA goes elsewhere. The guest must report exactly
one failure, wrong data in the first transfer.
