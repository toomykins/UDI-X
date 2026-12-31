# sii9022

[`udi_sii9022`](../../../drivers/udi_sii9022/PROVENANCE.md) above `udi_i2cbus` and
`udi_versatile_i2c`.

    make check-qtest GROUP=sii9022

* `board`: QEMU's `sii9022` and `i2c-ddc` on `vexpress-a9`. The model's trace has the
  register writes.
  * the EDID, against the test's own bus master, and that the chip switches to DDC and back,
  * every register write of an HDMI mode, a DVI mode and "off", and none for 22 bad requests,
  * an unbind of the driver, and then of the controller below, with twelve requests and the
    clock held low.

The model answers most reads with zero, never refuses its bus and has only one EDID. So the
other cases run on `versatilepb` with small memories at the addresses of the chip and the
display. The test plays the chip's part and hands the bus over.

* `chip`: the registers after a mode, two EDID blocks, a wrong sum, a chip that takes 100 ms
  and one that never hands over its bus, another slave that waits meanwhile, and a chip that
  does not answer at the first step, in the middle, or when it should take DDC back.
* `no-display`: DDC is there and nobody answers.
* `stuck`: a chip that never takes its bus back.
* `wrong-chip`, `no-chip`: the driver does not bind.

`make check-qtest-faults GROUP=sii9022` asks for another mode, withholds the bus and
changes the EDID. Each run must fail.
