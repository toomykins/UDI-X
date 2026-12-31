# udi_uftdi provenance

Original UDI-X code under BSD-3-Clause for the FTDI FT232BM USB serial
bridge. The structure of the serial operations follows
[udi_uart16550](../udi_uart16550/) and that of the USB bind and error
recovery [udi_umass](../udi_umass/).

Hardware facts come from these files. No code was taken from them:

- FreeBSD's `sys/dev/usb/serial/uftdi_reg.h` (BSD licence) for the requests,
  their values and the status bytes
- libftdi's `ftdi.h` (LGPL) for the purge values
- QEMU's `hw/usb/dev-serial.c` (GPL) for the baud rate codes and the
  behaviour of the model, and `chardev/baum.c` for the Baum packets in the test

FTDI's data sheet and application notes could not be downloaded, so nothing
was checked against them. Open points for a real chip:

- the idle status packet every 16 ms, which is common knowledge about FTDI
  chips and not relied on
- the purge values: 1 is "receive" and 2 is "transmit", as in the files above.
  A chip might have them the other way round. FLUSH RX would then drop
  data that is to be sent.

## Devices

| USB ID | Device | Child identifier |
|---|---|---|
| 0403:6001, release 4.00 | FT232BM, QEMU `usb-serial` | `ft232bm` |
| 0403:fe72, release 4.00 | Baum braille display, QEMU `usb-braille` | `baum-ft232bm` |

Other FTDI chips share the first ID with another release number and need
other divisors or a port number in each request. They do not match. The
driver gives a braille display a plain serial port. The Baum protocol is the
client's business.

## Limits

- 184 to 3000000 baud, where the divisor gives a rate within 3%. 7 or 8 data
  bits, 1 or 2 stop bits.
- One kind of flow control at a time: RTS/CTS, DTR/DSR or XON/XOFF. The driver
  also obeys and sends XON and XOFF itself, for a chip that leaves them in the
  data and for the client's buffer limits.
- The chip reports receive errors for a packet, not for a byte. The error is
  put on the packet's first byte, with `RX_ERR_IMPRECISE`.
- Each receive transfer is one packet, because QEMU does not end a longer one
  after a full last packet. At 3000000 baud that is about 5000 interrupts per
  second.
- FLUSH and unbind give a running transfer 50 ms to end before it is aborted.
  The USB host controller drivers may report 0 bytes for an aborted transfer,
  so the count that the client gets then is the least that was sent.
- `udi_channel_op_abort` takes back a DRAIN, a BREAK, a queued control request
  and a transmit request of which nothing was handed to the USB driver yet.
  Everything else runs its course.
- If the client disappears without an unbind (`UDI_CHANNEL_CLOSED`), the
  driver does not free the port. No environment here sends that event.
- SUSPEND and RESUME are acknowledged without any action.
- No RS-485, BREAK_ON and BREAK_OFF, wake-up or access to the EEPROM.

## Tested

QEMU 8.2.2 on x86-64, RV64 and AArch64 behind `qemu-xhci`, `piix3-usb-uhci`
and `pci-ohci`, with the group
[`uftdi`](../../host/minikernel/groups/uftdi/README.md).

`usb-braille` was tested with a socket and a script as the display. QEMU's own
`braille` backend needs a running BrlAPI server, which the test machine does
not have.

Not tested, as QEMU's model does not have it:

- a real chip
- a transmitter that is held up by the chip, and so the abort of a transmit
  transfer after its 50 ms
- changes of CTS, DSR, RI and DCD; parity, framing and overrun errors
- flow control by the chip. The model only takes the setting.
- mark and space parity. The model refuses them.
- an XOFF for a slow reader that becomes due just as a break starts
