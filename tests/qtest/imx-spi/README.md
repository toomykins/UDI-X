# imx-spi

[`udi_imx_spi`](../../../drivers/udi_imx_spi/PROVENANCE.md) on `sabrelite` (i.MX6),
`mcimx6ul-evk` (i.MX6UL) and `mcimx7d-sabre` (i.MX7D), on all 13 controllers of these
boards. The test is the client of each chip select and speaks the flash chips'
protocol.

    make check-qtest GROUP=imx-spi

| Case | Checks |
|---|---|
| `sabrelite` | The board's SST25VF016B, selected by a GPIO pin. JEDEC ID, reads of 1 to 65531 bytes against the image, an erased sector, and 64 bytes programmed two at a time. The image has them and nothing else in its 2 MiB changed. One read in seven transfers under a hold, while a request at another chip select waits. Commands at the other chip selects do not reach the chip. The port's other pins keep their levels |
| `sabrelite-ecspi5`, `mcimx6ul-ecspi4`, `mcimx7d-ecspi4` | A W25Q80BL at the controller's own chip select 0: ID, reads of 1 to 508 bytes, and a programmed page |
| `sabrelite-all`, `mcimx6ul-all`, `mcimx7d-all` | Four controllers at once, each with its interrupt line. Nothing is connected, and zeroes arrive |
| `settings` | CONREG and CONFIGREG during a transfer hold values worked out by hand for eight settings. The slowest clock gets its time to settle. With injected status values, a word that leaves the FIFO before its answer arrives costs a second interrupt and no wait for the timer. An interrupt that comes after the timer has finished a transfer is silenced at once. 20 transfers run by interrupts and not by the driver's timer |
| `refused` | Twelve impossible transfers, an unknown operation and a short buffer are refused before anything reaches the bus |
| `errors` | With injected register values: a stuck controller times out and lets go of the chip, a clock that ends late is waited for, and a busy or vanished controller and an overflow are reported. Interrupts of another device are not claimed. Afterwards the chip answers |
| `probe` | Four things that are not this controller are refused, and six wrong board descriptions, and a controller without an interrupt. One that firmware left running, with words in both FIFOs, works |
| `unbind` | A stuck transfer and 16 queued requests of two clients end, and more than the queues hold are refused. Twelve more unbinds come at different moments in eight transfers |

`make check-qtest-faults GROUP=imx-spi` changes a bit of a flash image, leaves the
chip select pin unconnected, never deselects an added chip, and withholds the
interrupts. Each run must fail.

What the test does for the board: it makes the pins of the third GPIO port outputs, as
firmware would. QEMU connects no chip select of an ECSPI to anything, so the test
moves the W25Q80BL's select line itself, around each transfer. That chip is not on the
real boards.

The model ignores clock and mode, and transfers take no time.
