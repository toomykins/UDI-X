# udi_at24

A driver for serial EEPROMs of the AT24C kind, from the AT24C01A with 128 bytes to
the AT24CM02 with 256 KiB, below [`udi_i2cbus`](../udi_i2cbus/PROVENANCE.md).

## Sources

The code is original. The hardware facts come from

* Atmel's datasheets for the AT24C01A to 16A (0180), AT24C32 and 64 (0336),
  AT24C128 and 256 (0670), AT24C512 (1116) and AT24CM01 (8812): sizes, pages,
  address bits, write cycles, acknowledge polling and write protection,
* Linux 6.17's `at24.c` for the device tree names and for the AT24CM02, whose
  datasheet was not at hand. Its page size is taken to be that of the AT24CM01,
* QEMU's `hw/nvram/eeprom_at24c.c`, for what the model does.

No Linux or QEMU code was copied.

## Interface

A `udi_gio` child with the `gio_type` "eeprom". `bind_ack` gives the size.
`UDI_GIO_OP_READ` and `UDI_GIO_OP_WRITE` move `data_buf` from or to the byte offset in
`udi_gio_rw_params_t`, with any length up to the end.

| Status | |
|---|---|
| `UDI_STAT_NOT_UNDERSTOOD` | beyond the end |
| `UDI_STAT_NOT_SUPPORTED` | another operation, or a write to one that is `read_only` |
| `UDI_STAT_DATA_ERROR` | what was written does not read back |
| `UDI_STAT_BUSY` | eight requests are waiting |
| others | of the bus, see [`i2c_gio.h`](../common/i2c/i2c_gio.h) |

A write that fails may have changed the bytes before the failure.

Open questions: `udi_gio` has no agreed name for a small memory, "eeprom" is new. The
way a slave is described and bound to
([`i2c_slave.h`](../common/i2c/i2c_slave.h)) is a draft.

## Behaviour

* The size, the page and the number of address bytes follow from the device tree
  name. At the bind a byte of each 256 bytes or 64 KiB is read, so a chip that is
  absent, or smaller than its name in I2C addresses, is refused. Otherwise a wrong
  name is not noticed: the chips do not say what they are.
* Writes are split at the pages. Each page is read back, since a chip with a high
  write protect pin acknowledges everything and keeps its old data.
* A transfer that is not acknowledged, or loses the arbitration, is repeated every
  ms, 25 times. The write cycle takes 5 to 20 ms.
* Unbind lets the transfer on the bus finish and ends the request there. It may
  have written some of its pages.

## Tests

`make check-qtest GROUP=i2c-eeprom` with QEMU 8.2.2 (`at24c-eeprom`) on
`orangepi-pc`, `cubieboard` and `bpim2u`, all twelve sizes. See the
[test](../../tests/qtest/i2c-eeprom/README.md).

## Limits

* Never run on hardware.
* The model has no write cycle, so the driver never waited for one. Lost
  arbitrations take the same path and are tested, with injected status values, and
  so is a chip that refuses a byte each time.
* The controller has to do transfers of any shape. SMBus hosts such as `udi_i801`
  can only do some, and the driver has no way around that. Then it does not bind,
  or the requests fail with `UDI_STAT_NOT_SUPPORTED`.
* Chips with other address bits or without the names of Atmel's are not
  supported, such as the 24LC1025, nor are protection registers and serial
  numbers.
* If another master writes, the check of a page can fail.
