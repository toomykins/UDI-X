# escc

[`udi_z8530`](../../../drivers/udi_z8530/PROVENANCE.md) with QEMU's `escc`, on
SPARCstation 5 and SPARCstation LX, two Power Macintosh, a Quadra 800 and a NeXTcube.
The boards differ in the spacing of the registers, the clock and its input, the
interrupts and the polarity of CTS. On the Suns a second chip has the keyboard and
the mouse.

    make check-qtest GROUP=escc

Serial lines, on every board (`ss5`, `lx`, `mac99`, `g3beige`, `q800`, `next-cube`),
with the test at the far end of both:

* Rates from 50 baud to the highest, with 5 to 8 bits, parity and stop bits. The
  model works the settings out of the registers and shows them in its trace.
  Both channels have different ones. Ten impossible settings are refused.
* 1 to 1000 bytes in and out of both channels at the same time, driven by
  interrupts. Five-bit characters are cut off as they should be.
* DTR and RTS, and all inputs. RTS/CTS and XON/XOFF in both directions lose
  nothing. DRAIN, FLUSH and priority characters.
* A break is sent for its time, held back data follows, and an abort ends it.
  A received break, and injected framing errors, parity errors and overruns, are
  reported with their character.
* The client of one channel leaves and returns while the other goes on.
  Unbinding with output that waits and a break under way returns the requests
  and turns the chip off, also after SUSPEND. Bound again, both lines work.
* New settings wait until the last character has left, also if RTS changes.

The other cases are on a Sun:

* `keyboard`: 113 keys report the HID usage of their name.
  Motion and buttons arrive unchanged. A client that keeps the events loses
  no key release and no motion. All settings of the LEDs reach the keyboard. A full
  or stuck transmitter, a keyboard that restarts, a broken mouse packet
  and a mouse at another rate are handled. Unbind with requests under way.
* `both`: both chips at the same time.
* `suspend`: SUSPEND holds output, keys and LED requests. RESUME restores the
  settings, although one was changed, releases the keys and goes on. A chip that
  is missing at RESUME is reported as gone.
* `gone`: chips that read as all ones are reported as gone.
* `refuse`: no chip, too few registers, a slow clock and one without 9600 baud are refused. A
  node without interrupt and clock works.

`make check-qtest-faults GROUP=escc` changes one bit on the line, asks for another
rate, presses another key, moves the mouse one step more, sets another LED, does
not suspend, and withholds the interrupts. Each run must fail.

Limits of the model: characters take no time, the transmitter is never full, and
there are no FIFOs, second clock input, parity errors, modem inputs or end of a
break. These states are injected into the registers, except for the clock input,
of which only the register is checked, and the end of a break, which is untested. The `serials` client replaces `serial`, which serves one port.
Not covered are a failed interrupt attach, which was only tried by hand (the
driver polls, and its unbind is clean), and a client that closes its channel
without an unbind.
