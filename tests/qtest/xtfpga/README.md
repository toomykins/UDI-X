# xtfpga

[`udi_xtfpga`](../../../drivers/udi_xtfpga/PROVENANCE.md) on the FPGA registers of
QEMU's Xtensa boards. The test reads and writes the registers itself to see what the
driver did.

    make check-qtest GROUP=xtfpga

* `kc705`, `lx60`, `lx200`, `ml605-be`, `kc705-nommu-be`: each LED alone, 200 random
  writes, each switch, functions, and requests that must be refused. Four consumers read
  the clock's frequency, each by its own index only, and cannot change it. An unbind comes
  with 12 writes under way: each must be answered, and the LEDs show the last one that was
  served. The LEDs stay as they were across unbind and bind.
* `refused`: registers that read as zeroes or ones, and too few of them.

`make check-qtest-faults GROUP=xtfpga` changes an LED behind the driver's back and expects
another frequency. Each run must fail.

The model's switches are always off, so their register is injected. The register that resets
the board is not used.
