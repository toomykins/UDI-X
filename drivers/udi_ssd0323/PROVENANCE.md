# udi_ssd0323

A `udi_x_display` driver for a 128x64 OLED panel in 16 shades of grey with the Solomon Systech
controller SSD0323, as on the LM3S6965 evaluation board. It is a device on an SPI bus
([`spi_gio.h`](../common/spi/spi_gio.h)) with `compatible` `solomon,ssd0323`, a name of this
project's in the manner of the device tree bindings for its successors.

## Sources

The code is original. The controller's data sheet was not at hand. The facts come from

* `hw/display/ssd0323.c` and `hw/arm/stellaris.c` in QEMU, for the commands, the memory and the
  wiring. No QEMU code was copied;
* general knowledge of the controller and the board, for what the model ignores: the way from the
  memory to the panel (command A0h, 52h), the line offset (A2h, 4Ch) and the 4 MHz of the bus.
  These values are not checked.

## Interface

One connector with one mode and `CAP_FLUSH_DATA`: pixels come with `flush_req` in XRGB8888 or
RGB565 and become shades of grey. There is nothing to map, no flip, no backlight and no vertical
blank. [`../common/oled/oled.c`](../common/oled/oled.h), the upper half, keeps the picture and is
shared with `udi_ssd0303`.

The panel has a pin that tells commands from pixels. The SPI controller's driver has to move it
with each transfer, `SPI_GIO_DATA`, which is new in `spi_gio.h` and works with `udi_pl022` only.
The driver refuses to bind without. Open question: the pin belongs to a GPIO controller, and
UDI-X has no way yet for a driver to use a pin of another one. So the pin is a register in the
description of the SPI controller, like its chip selects.

## Behaviour

* Only the part that has changed is sent, two pixels in a byte.
* Any error on the bus is `UDI_STAT_HW_PROBLEM` for the client. The next request tries again.
* A modeset clears the panel. DPMS and suspend switch it off, and a resume sets it up and sends
  the picture again, as it may have had no power. If that fails the client gets
  `EVF_STATE_LOST`.
* Unbind switches the panel off.

## Limits

* It has not run on hardware.
* The controller cannot be read: an absent panel goes unnoticed.
* The grey scale, contrast and currents stay as the controller has them after its reset. If the
  board has to pulse the reset pin or switch the panel's supply, firmware must do it.
* The model shows a panel that is off like one that is on, and ignores A0h but for one bit. The
  test looks at the command on the bus.
* Other panel sizes have no driver.

## Tests

`make check-qtest GROUP=stellaris-oled` with QEMU 8.2.2, device `ssd0323` on `lm3s6965evb`. See the
[test](../../tests/qtest/stellaris-oled/README.md).
