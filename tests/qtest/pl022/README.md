# pl022

[`udi_pl022`](../../../drivers/udi_pl022/PROVENANCE.md) on `lm3s6965evb`, with an SD
card and an OLED display on two chip selects, and on `highbank`, with a flash
chip. The test is the client of each chip select and speaks the devices' protocols.

    make check-qtest GROUP=pl022

| Case | Checks |
|---|---|
| `sdcard` | The card starts, with 80 clocks for nobody first, and stays selected while the test waits for its answers. Six blocks match the image and their CRC. A written block is in the image and nothing else in its 8 MiB changed. A request for the display waits while the card holds the bus |
| `oled` | A picture of 4096 bytes. A screendump shows every pixel |
| `flash` | JEDEC ID, reads of 1 to 65531 bytes against the image, and a programmed page, which is in the image with nothing else changed |
| `loop` | Loopback with 4, 8, 12 and 16-bit words. CR0 and CPSR hold values worked out by hand for seven settings. Lengths from 1 to 4096 bytes come back, by interrupts and not by the driver's timer |
| `refused` | Ten impossible transfers, an unknown operation and a short buffer are refused before anything reaches the bus. Settings cannot change under a hold |
| `errors` | With injected register values: a stuck port times out in 3 to 20 ms and lets go of the card, a busy or vanished one and an overrun are reported. Interrupts of another device are not claimed. Afterwards the card writes and reads back a block |
| `probe` | Another maker's port is refused and not touched. So are six wrong board descriptions and a port without an interrupt |
| `unbind` | A stuck transfer and 16 queued requests of two clients end, more than the queues hold are refused, and the card is let go. Bound again, the driver gets rid of words that this left in both FIFOs. Twelve more unbinds cut a transfer short after 0 to 440 interrupts |

`make check-qtest-faults GROUP=pl022` changes a bit of the card's and the flash
chip's image and a pixel, leaves the card's select pin unconnected, and withholds
the interrupts. Each run must fail.

What the test does for the board: `lm3s6965evb.h` makes the select pins and the
display's command/data pin outputs, as firmware would. The test switches the
latter. The model has no frame output, so on `highbank` the test moves the
flash chip's select line itself, around each transfer. That chip is not on the
real board.

The model draws the display's picture whenever the card is idle, as QEMU
wires both to one pin. So the display's own select pin, A3, is written but
proves nothing. The model ignores clock and mode, and transfers take no time.
