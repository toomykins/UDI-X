# udi_sii9022

The HDMI transmitter SiI9022 of Silicon Image, now Lattice (`sil,sii9022`,
`sil,sii9022-tpi`), below [`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md). It turns the parallel
picture of a display controller, such as the PL111 of Versatile Express, into HDMI or DVI, and
passes the display's I2C bus, DDC, on to the one it is on.

## Sources

The code is original. The hardware facts come from

* Linux 6.17's `sii902x.c`, for the registers, the order of the steps, and the pause after a
  STOP on DDC,
* QEMU 8.2.2's `hw/display/sii9022.c` and `i2c-ddc.c`, for what the model does,
* CTA-861 and VESA's E-EDID, for the infoframe and the sum of a block, from general
  knowledge of them.

The chip's Programmer's Reference was not at hand. No Linux or QEMU code was copied.

## Interface

One `udi_gio` child with the operations in [`sii9022_gio.h`](sii9022_gio.h), a draft of
version 0.9: status, EDID, mode, off.

Open questions:

* UDI-X has a display metalanguage but nothing for a chip between a controller and its
  display. The client has to know both.
* An I2C slave has no interrupt in the draft of `i2c_slave.h`, so a client must ask
  whether a display is plugged in.

## Behaviour

* The I2C controller must take 129 bytes in one transfer, for an EDID. The driver does not
  bind above one that takes less, such as an SMBus host.
* The bind selects the chip's TPI registers, checks its ID and gives back a DDC bus that
  somebody has left connected. It leaves the output as it is, and so does the unbind.
* For an EDID the driver holds the I2C bus until the chip has its DDC back, for nobody
  else may meet the display's slaves. The chip has 0.5 s for each direction. If it does not
  answer, the driver tries five times to give DDC back.
* A block with a wrong sum is an error. Blocks above 1 need a segment pointer and are not
  offered.
* A mode is set up with the output off. The input is 24 bits of RGB, one clock for each
  pixel, 25 to 165 MHz.

## Tests

`make check-qtest GROUP=sii9022` with QEMU 8.2.2: the chip of `vexpress-a9`, and on
`versatilepb` a memory in its place, to test what the model does not have. See the
[test](../../tests/qtest/sii9022/README.md).

## Limits

* Never run on hardware, and no picture was ever seen: QEMU's model has none.
* The model shows the EDID on the bus at all times. That it needs the
  switch is not tested.
* No sound, no CEC, no HDCP, and no reset line.
