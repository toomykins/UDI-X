# imx-i2c

[`udi_imx_i2c`](../../../drivers/udi_imx_i2c/PROVENANCE.md) on five i.MX boards
(`imx.i2c`, all 17 controllers) and two PowerPC boards (`mpc-i2c`). `imx25-pdk` also
runs in `qemu-system-aarch64` and `mpc8544ds` in `qemu-system-ppc64`.

    make check-qtest GROUP=imx-i2c

* **EEPROM**, on each board. Its content is a file that the test makes. All of it
  is read in pieces of 1 to 1024 bytes. After each write, of 1 to 1022 bytes, the
  whole file is compared. Each byte on the bus takes exactly one interrupt.
* **Counted reads** of 1, 2 and 32 bytes. Counts of 0, 33 and 255 are errors, and
  the bus works after them.
* **All buses**: each has a slave of its own, QEMU's `i2c-echo`, which returns three
  bytes and refuses a fourth. A scan of each bus finds this one and no other. All
  buses of a board work at the same time.
* **Clock dividers** for four input clocks and two bus speeds.
* **DS1338**, the clock of the PowerPC boards. It says the time given to QEMU, goes
  on to the next year, and keeps 56 bytes.
* **Requests**: of twelve at once the driver serves those that it has room for.
  Wrong ones, and those for the controller's own address, never reach the bus.
* **Errors**, for both families: injected status values, a bus that is busy for 12 ms
  or for ever, a START that does not happen, a STOP that takes 12 ms or does not
  end, a bus that is free when the last byte's interrupt comes, as PowerPC chips
  do it, a transfer without interrupts, and unbinding with one request on the bus and
  two in the queue. A controller that does not keep its divider is refused, and
  works when it is bound again. So is an MPC5200's.
* **A shared interrupt**: the driver leaves those of another device alone.
* **Order of accesses**: the models accept a missing negative acknowledge and a
  wrong order of STOP and the last read. So the test compares every access to the
  control and data registers, from QEMU's trace, with the sequence that a chip needs.

`make check-qtest-faults GROUP=imx-i2c` changes a bit in the file or in what is
written to it, expects another time, and withholds the interrupts. Each run must
fail.

The models have no bus timing, no other master and no slave that stretches the
clock. They transfer a byte at the moment of the register access and raise no
interrupt for a refused one. Setting the DS1338 is not checked, because QEMU then
mixes the host's clock with the virtual one.
