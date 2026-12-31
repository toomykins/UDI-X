# zynq-spi

[`udi_zynq_qspi`](../../../drivers/udi_zynq_qspi/PROVENANCE.md) with every SPI and flash
controller of `xilinx-zynq-a9` (in the 32-bit and the 64-bit QEMU), `xlnx-zcu102` and
`xlnx-versal-virt`, and the flash chips that these boards have. The test is the client of
each chip select and speaks the chips' protocol.

    make check-qtest GROUP=zynq-spi

| Case | QEMU devices | Checks |
|---|---|---|
| `zynq-spi0`, `-spi1` | `xlnx.ps7-spi` | For each of 4 chips: the limits, the JEDEC ID, 24 read commands of 1 to 20001 bytes against the image, an erased sector and five programs of 1 to 256 bytes, which are in the image with nothing else changed. One request of 65536 bytes. Interrupts are counted, and unbind leaves the controller off |
| `zcu102-spi0`, `-spi1` | `xlnx.ps7-spi` | The same with one chip |
| `zynq-qspi`, `-a64` | `xlnx.ps7-qspi` | The same, and 32 reads of 0 to 65536 bytes through the window |
| `zynq-qspi-dt` | `xlnx.ps7-qspi` | The same without the window, as device trees describe it, and so without flash reads |
| `zcu102-gqspi` | `xlnx.usmp-gqspi`, `xlnx.csu_dma` | The same with 4 chips on two buses, and 48 flash reads, by DMA from 4 bytes on |
| `versal-ospi` | `xlnx.versal-ospi` | The same with 4 chips and read commands of up to 256 bytes. The flash reads are done by the processor after DMA has failed, see below |
| `versal-ospi-commands`, `-odd` | | A page program in pieces, with 3 address bytes, of lengths that are not whole words, and one across the end of a page, which is refused |
| `versal-ospi-dma` | | The driver's half of a DMA transfer: the test takes the addresses from the registers and writes the data to memory in the engine's place |
| `versal-ospi-mux` | | The multiplexer of the window is switched for each use and restored |
| `*-clocks` | | The configuration register holds values worked out by hand for seven modes and clocks. Two slower ones are refused |
| `*-refused` | | Impossible requests are refused, 10 to 20 for each controller. A held chip select takes no other settings, and requests for other chips wait for the end of the hold |
| `*-errors` | | With injected register values: a slow, a hanging and an absent controller, lost data and DMA errors are reported within a time limit, and the next request works. A lost interrupt costs time only. Interrupts of another device are not claimed |
| `*-probe` | | Wrong board descriptions, an absent and another controller are refused and nothing is changed. What a boot loader left behind does no harm |
| `*-unbind` | | A hold and 16 queued requests of two clients end, more than the queues take are refused, and a transfer under way is stopped. A DMA engine may finish first. 12 more unbinds come after 0 to 11 passes of the main loop. Bound again it works |

`make check-qtest-faults GROUP=zynq-spi` changes a bit of the images or of a page on its
way to the chip, and withholds the interrupts. Each run must fail.

What this does not show:

* `xlnx.csu_dma` moves data for the ZynqMP only. On the Versal, QEMU 8.2 does not let it
  read the controller's window ("Blocked re-entrant IO" in `qemu.log`). Later versions
  exempt the window from that check. The cases that read flash there allow the model's
  complaint about it, and check that it has no other.
* `versal-ospi-mux`: the model wants the multiplexer the other way round for the
  processor, so no data can arrive when the driver switches it. The case checks the
  register's values and that the failures are reported.
* The models ignore clocks and modes, and their transfers take no time. Many of the
  later unbinds find a request in the queue or finished, not halfway.
* `xlnx.versal-ospi` and `xlnx.usmp-gqspi` do not show their chip selects in a register. That
  the right chip answers, and that commands end, is seen from the data.
