# udi_ipoctal provenance

Original code for this port (BSD-3-Clause). The structure (one trans in
flight per port, receive ring, flow control, control request states, service
timer) follows `udi_pl011` and `udi_uart16550` of this project. No code was
taken from QEMU, Linux or another driver.

## Hardware references

* Philips SCC2698B product specification, 31 January 2000: registers, mode
  bits, rate set 2, command timing, interrupt status and mask.
* The TPCI200 manual was not available. These facts come from QEMU's
  `hw/ipack/tpci200.c` and the register definitions in Linux
  `drivers/ipack/carriers/tpci200.h`: BAR use, the slots' control registers,
  the status register, the byte order bits of the PCI9030, and the layout of
  the I/O, ID and INT spaces.
* QEMU's `hw/char/ipoctal232.c` and Linux `drivers/ipack/devices/ipoctal.h`:
  how the module wires the UART (channels 0x10 apart, blocks A and B on INT0,
  C and D on INT1), its ID PROM, and output configuration 0x80 for RTS.
* The ID PROM's CRC (CCITT polynomial, start 0xFFFF, low byte of the
  complement) was checked against the PROM in the QEMU model.

Two points differ between sources. Linux names the parity bit of MR1 the other
way round. The driver follows the datasheet: 0 is even, 1 is odd. The
datasheet says that bit 3 of the output configuration register selects power
down when set, and also that it must be set after power up. The driver leaves
it 0, as Linux does.

## Behaviour

* PCI 1498:30c8 only. Modules are taken by ID PROM: format 1, a good CRC,
  manufacturer 0xF0, model 0x22. Other modules are named in the log and left
  alone. A carrier without a known module binds without children.
* One `udi_x_serial` child per channel. Its `address_locator` is
  `slot.channel`, for example `2.5`.
* 5 to 8 data bits, all parities, 1 and 2 stop bits, 1.5 with 5 data bits.
  Rates: 75, 110, 150, 300, 600, 1200, 1800, 2000, 2400, 4800, 9600, 19200 and
  38400. The two channels of a block share the choice of rate set, so 50,
  134.5, 200, 1050 and 7200 baud are refused, as are timer rates.
* RTS/CTS and XON/XOFF flow control. There are no DTR, DSR, DCD or RI lines.
* A 20 ms timer services the ports if an interrupt is lost. It also reads the
  slots' control registers. If they do not hold what was written, the carrier
  counts as gone: requests end with `UDI_STAT_NOT_RESPONDING` and each client
  gets `UDI_X_SERIAL_RX_GONE`.

## Tested

QEMU 8.2.2, `-device tpci200` with `-device ipoctal232` in each of the four
slots, on x86-64 (`pc` and `q35`), RV64 `virt` and AArch64 `virt`, by
[`host/minikernel/groups/ipoctal`](../../host/minikernel/groups/ipoctal/README.md).

## Not tested

* Real hardware.
* What the model leaves out: baud rates on the wire, RTS and CTS, sent
  breaks, parity, framing and overrun errors, a slot that does not answer,
  and a transmitter that takes time to send. QEMU sends each byte at once.
* The model does not store the rate, RTS or the output configuration in a
  readable place, so the tests cannot check these writes.
* Modules with a wrong CRC or another ID: QEMU has none.
* What needs register accesses that take time or fail. This host finishes each
  one at once and reports no failures. The same goes for requests that meet a
  service under way, a refused interrupt attach, and a client that goes
  without an unbind request.
* The IP-Octal 422 and 485, which have other model numbers, are not matched.
