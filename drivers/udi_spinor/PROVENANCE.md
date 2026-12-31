# udi_spinor

A driver for serial NOR flash chips, and for two SPI EEPROMs, behind any SPI
controller that has a driver here. It offers the chip as one disk.

## Sources

The driver is original. Only one source was at hand while it was written: QEMU
9.2's `hw/block/m25p80.c`, for the IDs, sizes and erase sizes of the chips, the
command numbers and what the models do. Facts only. The tests ran on QEMU 8.2.2.

The rest is general knowledge that was **not checked against a document**: the
layout of the SFDP tables (JEDEC JESD216), the protection and error bits of each maker,
which chips have commands with 4 address bytes, which IDs are shared by chips with
different erase units, and the worst-case times. The SFDP parser agrees with the
tables of seven chips in QEMU. Check the data sheet before use on a real chip.

No QEMU code was copied.

## Interface

The parent is a chip select of an SPI controller, a `udi_gio` child with
`gio_type` "spi" and one of these as `compatible`:

| `compatible` | Chip |
|---|---|
| `jedec,spi-nor` | Any with a JEDEC ID |
| `atmel,at25128`, `atmel,at25256` | EEPROMs, which have no ID. 16 and 32 KiB |

The driver uses [`../common/spi/spi_gio.h`](../common/spi/spi_gio.h) and, if the
controller has them, the operations for one direction and the fast read of
[`../common/spi/spi_flash_gio.h`](../common/spi/spi_flash_gio.h). It refuses a
controller that may deselect the chip between two bytes.

The child is a `udi_x_blk` 0.91 (draft) disk with blocks of 512 bytes. The erase unit
is reported as the physical block size and the discard granularity.

## Behaviour

* The chip is found by its ID in the table in `chips.c`. Any other is described by
  its SFDP tables, or refused if it has none that make sense. Seven of the chips in
  QEMU take that way, among them those whose ID says too little.
* Chips above 16 MiB get commands with 4 address bytes where they have them, or the
  mode for it. That mode ends at unbind, so that a boot ROM finds the chip.
* A write reads first. It does nothing if the data is there, and does not erase if
  only ones become zeroes. Otherwise it keeps what else is in the erase unit in memory,
  erases, programs and compares. A failure is tried once more, after a new look at the
  chip. **If the power fails in between, the rest of the unit is lost, too.** There is
  no wear levelling: this is no place for a file system that writes often.
* Discard erases the whole units in its range and leaves the rest alone. FLUSH has
  nothing to do.
* A chip with any protection bit set is read-only as a whole, since the part that a
  bit protects differs from chip to chip. The driver does not change bits that last.
  It clears those that the AT26, AT25DF, S33 and SST25 families set at each power-up,
  unless the status register is locked.
* Errors in the status of Spansion and the flag status of Micron are noticed and
  cleared, also those from before the bind. The other chips say nothing, which is why
  each write is compared.
* Suspend waits for the request under way and holds the others. Resume identifies the
  chip and sets its mode again, as it may have lost its power.
* An unbind lets the erase unit under way finish, which may take seconds on real
  chips.

## Limits

* One data line, the plain read command, 20 MHz (5 MHz for EEPROMs). No dual, quad
  or octal transfers.
* The uneven sectors at one end of some Spansion chips (S25FL-P, S25FL-S, S25FS-S) are
  not known to the driver. On the FS chips, which are delivered with small sectors at
  the start, the first unit of 256 KiB may not get erased. The comparison notices it, and the
  write fails.
* DataFlash with pages of 264 bytes (a real AT45DB081D) is recognised and refused. QEMU's
  `at45db081d` has the ID but takes the commands of an M25P80, and works.
* QEMU's EEPROMs are 8 times as large as the real ones, 128 and 256 KiB. The driver
  uses the real sizes. The model of the smaller one cannot be told from the other.
* It has not been tried on hardware.

## Tests

`make check-qtest GROUP=spi-nor`, see its
[README](../../tests/qtest/spi-nor/README.md).
