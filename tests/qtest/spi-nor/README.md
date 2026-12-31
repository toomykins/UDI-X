# spi-nor

[`udi_spinor`](../../../drivers/udi_spinor/PROVENANCE.md) with all 134 SPI flash chips
and EEPROMs of QEMU 8.2 on `ast2600-evb`, behind `udi_aspeed_smc`, and with the chip of
`sabrelite` behind `udi_imx_spi`. The test is the client of the block device.

    make check-qtest GROUP=spi-nor

| Case | Checks |
|---|---|
| `chips-a` to `chips-t` | Up to seven chips at once. For each: its size, reads at the start, the end and on both sides of 16 MiB against the image, a write to erased flash, one over data, an erased unit, and a range that takes the large erase command. The image has them, and no other byte of it changed |
| `sabrelite` | The same with a controller that sends and receives at once |
| `list` | QEMU's list of flash chips and the table of this test are the same, and each chip is in one of the cases above |
| `protect` | A protected chip can be read and not written, and keeps its protection. Chips that protect themselves at power-up are unlocked, but not if the status register is locked. Protection that appears during use makes the write fail and is reported |
| `modes` | Three chips of 32 MiB, reached with 4 address bytes in both ways, take 3 after unbind. Chips left in the other mode, or ready to write, are found |
| `commands` | QEMU's trace of the chips: which commands arrive for a write to erased flash, the same data again, data over data, whole blocks and discards. No byte is programmed that is not erased |
| `errors` | With injected status values: a busy chip is waited for, one that stays busy or vanishes fails and works again later, and errors that Micron and Spansion chips report are cleared and the write is repeated without loss. An error from before the bind does not prevent it |
| `power` | Suspend and resume. A write under way ends first, a request waits for the resume, also one that comes while the chip is not ready yet, and a chip that lost its address mode gets it back. Unbind while suspended |
| `controller` | Requests fail when the SPI controller does, and the chip works again afterwards. A controller that goes away is reported, and the driver can be unbound and bound again |
| `refused` | Chip selects without a chip, also with the name of an EEPROM. Ranges and operations that do not exist |
| `unbind` | Ten unbinds at different moments of a write of 64 KiB leave each erase unit as it was or as it shall be. One during a read |
| `sfdp` | The parser of the SFDP tables alone: tables with one change each, and two million random ones |

`make check-qtest-faults GROUP=spi-nor` changes a bit of what the test expects, and
leaves out the protection. Each run must fail.

The models are never busy and do not clear the write enable bit after a command, so
these two things are not what the test sees. They ignore the protection when they
erase. `m25p80` and its relatives in QEMU accept commands that the real chips lack; the
driver does not use them, and QEMU's log of guest errors is empty except where a case
allows it: for the AT45DB081D, whose status command the model does not know, in `protect`,
and with traces.
