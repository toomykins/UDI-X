# udi_ssd0303

A `udi_x_display` driver for a 96x16 OLED panel with the Solomon Systech controller SSD0303,
as on the LM3S811 evaluation board. It is a slave on an I2C bus
([`i2c_slave.h`](../common/i2c/i2c_slave.h)) with `compatible` `solomon,ssd0303`, a name of this
project's in the manner of the device tree bindings for its successors.

## Sources

The code is original. The controller's data sheet was not at hand. The facts come from

* `hw/display/ssd0303.c` and `hw/arm/stellaris.c` in QEMU, for the commands, the control bytes
  and the columns that the panel uses. No QEMU code was copied;
* general knowledge of Solomon's controllers of this family, for what the commands do that the
  model ignores.

## Interface

One connector with one mode and `CAP_FLUSH_DATA`: pixels come with `flush_req` in XRGB8888 or
RGB565. A pixel is on from half of the full brightness. There is nothing to map, no flip, no
backlight and no vertical blank. [`../common/oled/oled.c`](../common/oled/oled.h), the upper half,
keeps the picture and is shared with `udi_ssd0323`.

## Behaviour

* Only the pages of 8 lines and the columns that have changed are sent.
* Any error on the bus is `UDI_STAT_HW_PROBLEM` for the client. The next request tries again.
* A modeset clears the panel. DPMS and suspend switch it off, and a resume sets it up and sends
  the picture again, as it may have had no power. If that fails the client gets
  `EVF_STATE_LOST`.
* Unbind switches the panel off.
* An argument is always the last byte of its transfer. The model needs that.

## Limits

* It has not run on hardware. How the panel is wired, and so whether the picture has the right
  way up there, is not known. Contrast, precharge and the like stay as the controller has them
  after its reset. If the board has to pulse the reset pin, firmware must do it.
* The model shows a panel that is off like one that is on. The test looks at the command on the
  bus.
* Other panel sizes have no driver.

## Tests

`make check-qtest GROUP=stellaris-oled` with QEMU 8.2.2, device `ssd0303` on `lm3s811evb`. See the
[test](../../tests/qtest/stellaris-oled/README.md).
