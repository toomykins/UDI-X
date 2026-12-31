# stellaris-oled

The OLED panels of both Stellaris boards:
[`udi_ssd0303`](../../../drivers/udi_ssd0303/PROVENANCE.md) on `lm3s811evb`, above
`udi_i2cbus` and `udi_stellaris_i2c`, and
[`udi_ssd0323`](../../../drivers/udi_ssd0323/PROVENANCE.md) on `lm3s6965evb`, above `udi_pl022`.
The test compares every pixel of QEMU's screendump with its own canvas, and listens to the
commands on the bus.

    make check-qtest GROUP=stellaris-oled

* `mono` and `grey` do the same with the two panels:
  * the mode list, and a modeset that clears a panel full of rubbish,
  * whole pictures and four parts at once, in XRGB8888 and RGB565, with single pixels, lines and
    odd edges, and the brightness of red, green, blue and white,
  * rectangles outside the panel, too little data, and modes, pitches and controls that do not
    exist: nothing of these reaches the bus,
  * DPMS, and a change while the panel is off,
  * suspend, then the test overwrites the panel's memory past the driver, and resume,
  * an error on the bus in a flush and in a resume. The second makes the client hear that the
    state is lost. The errors come from false values for the reads of the bus driver,
  * twelve flushes at once and an unbind, and a new bind.
* `absent`: nobody has the address. There is no display.
* `no-pin`: the SPI controller has no pin to tell pixels from commands. There is no display.

`make check-qtest-faults GROUP=stellaris-oled` changes a pixel that the client sends, holds the
pin for commands, and leaves the panel's memory alone during the suspend. Each run must fail.

QEMU ignores the commands for on and off, start line, offset and mirroring. That the panel is
off is only seen as the last command on the bus.
