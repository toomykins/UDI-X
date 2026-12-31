# r2d-fpga

[`udi_r2d_fpga`](../../../drivers/udi_r2d_fpga/PROVENANCE.md) on the board registers of
`r2d`, the Renesas R2D-PLUS, little- and big-endian (`r2d-eb`).

    make check-qtest GROUP=r2d-fpga

* The bind changes neither the pins nor the interrupt mask, and does not switch the
  board off.
* Each of the 16 pins goes high alone. 200 random writes with random masks change what
  they should, read back from the register and through the driver.
* 13 bad requests to the pins and 6 to the power child are refused and do nothing.
* POWER_GIO_OP_OFF switches the machine off: QEMU reports `guest-shutdown`. The test
  has it only stop the machine, so the driver sees that it goes on and says so after a
  second. A write to the pins that waited is then done.
* Unbind ends eight writes and a power-off that are under way. The driver binds again.
* `refused`: three wrong versions, the other byte order, too few registers and
  another name do not bind.

`make check-qtest-faults GROUP=r2d-fpga` changes a pin behind the driver's back and
asks for something else than the power-off. Each run must fail.

The model keeps the interrupt mask, the output port and the version. It has no LEDs
and no other registers.
