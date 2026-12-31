# aspeed-smc

[`udi_aspeed_smc`](../../../drivers/udi_aspeed_smc/PROVENANCE.md) with all 11 flash
and SPI controllers of `palmetto-bmc` (AST2400), `ast2500-evb`, `ast2600-evb` and
`ast1030-evb`, and one to three flash chips on each. The test is the client of
each chip select and speaks the chips' protocol.

    make check-qtest GROUP=aspeed-smc

| Case | Checks |
|---|---|
| `ast2400-fmc`, `-spi1` | For each chip select with a chip: the JEDEC ID, six reads by commands, 32 to 64 reads of 0 to 65536 bytes through the window, by DMA and beyond the window against the image, and an erased sector and a programmed page, which are in the image with nothing else changed. An empty chip select reads 0. The configuration register allows writes and has the right kind of flash. Each chip select has the expected window, and unbind restores the registers |
| `ast2500-fmc`, `-spi1`, `-spi2` | The same |
| `ast2600-fmc`, `-spi1`, `-spi2` | The same |
| `ast1030-fmc`, `-spi1`, `-spi2` | The same |
| `*-clocks` | The control register holds values worked out by hand for eight clocks, or the clock is refused |
| `ast1030-fmc-unreachable` | DMA memory that the engine cannot address is noticed before a transfer, and the reads are right without DMA |
| `refused` | 19 impossible requests are refused, and a held chip select takes no other settings. A request for another chip waits for the end of the hold |
| `errors` | With injected register values: a controller that is gone or ignores its settings is reported. Without a grant for the DMA engine, a lost interrupt or a transfer that does not end, the data is still right, within a time limit. Interrupts of another device are not claimed. The engine is not used if its address register loses a bit of the DMA memory's address |
| `probe` | Six wrong board descriptions are refused, and so are an absent controller and one that does not move its windows. Registers are as before. Windows that firmware has opened stay where they are, and a chip that it left selected is let go. DMA works without an interrupt |
| `unbind` | A hold and 16 queued requests of two clients end, and more than the queues take are refused. A DMA transfer is stopped. 36 more unbinds cut DMA reads after 0 to 11 passes of the main loop, and find SEND and RECEIVE in the queue. Bound again it works |

The interrupts of the FMCs are counted. SPI1 of the AST2400 and both of the AST2500
have no DMA engine. QEMU connects no interrupt for any SPI1 or SPI2.

`make check-qtest-faults GROUP=aspeed-smc` changes a bit of the images or of a
page on its way to the chip, and withholds the interrupts. Each run must fail.

What the test does for the board: `ast1030-evb` gets chips of other models with
the machine's `fmc-model` and `spi-model`. Its DMA engines have a link of their
own to the static RAM, so the test uses `.ram_region`. QEMU 8.2 leaves out bit 18
of their RAM addresses, so the DMA memory is in the upper 256 KiB.
