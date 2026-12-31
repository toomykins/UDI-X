# udi_uartlite provenance

Original code for this port (BSD-3-Clause): Xilinx' UART Lite as a `udi_x_serial`
provider. The io engine, the receive ring, flow control and the bridge and provider
skeletons come from this project's `drivers/udi_sifive_uart`. The registers, the PIO
lists, the error reports, the interrupt scheme, the attributes and the probe are new.

## Sources

- The register header of Xilinx' bare-metal driver (`xuartlite_l.h`, MIT): registers,
  16-byte FIFOs, error bits that a read of STATUS clears. Facts only.
- Linux's `drivers/tty/serial/uartlite.c` and its binding, read for facts only: the
  `compatible` names, and that rate and format are fixed when the FPGA is built. No
  code was taken from Linux.
- QEMU's `hw/char/xilinx_uartlite.c`, read for what the model leaves out. No code
  was taken from it.

Xilinx' product guide for the core (PG142) could not be downloaded, so nothing here has
been compared with it.

## What the platform has to provide

- Register set 0, 16 bytes, 32-bit accesses. `plat_big_endian` if the bus is
  big-endian, as on the PLB of a big-endian MicroBlaze or PowerPC.
- `uartlite_baud`: the rate, `current-speed` or `xlnx,baudrate` in a device tree. The
  driver does not bind without it. `uartlite_data_bits` (default 8) and
  `uartlite_parity` (0 none, 1 odd, 2 even; default 0) are the rest of the format.
- Interrupt 0, as a rising edge. The core sends a pulse, which the driver's
  preprocessing only looks at, so a level input that needs the cause removed first
  does not work. Without the interrupt the driver polls every 20 ms, too slowly
  for more than 16 bytes in that time.

## Limits

- One rate and format. SET_LINE accepts that format and rates within 1/32, and
  answers with the real rate.
- XON/XOFF, but no RTS/CTS and no break: the hardware has neither. It reports a
  received break as a framing error.
- An error is reported with the bytes that were read next, as imprecise. Several
  errors between two reads of STATUS count as one.
- DRAIN finds out in steps of 20 ms that the line is idle.
- FLUSH also discards what is in the transmit FIFO, which was acknowledged.
- Nothing is saved for a suspend. `udi_channel_op_abort` is not acted on.

## Open question

`udi_x_serial` says that a line starts at 9600 8N1. This UART cannot do that. The
driver reports its rate as both `min_baud` and `max_baud`, but a client cannot ask
for the number of data bits or the parity.

## Public test

`make check-qtest GROUP=xilinx-soft` runs this driver on QEMU's
`petalogix-s3adsp1800` in both byte orders. See its
[README](../../tests/qtest/xilinx-soft/README.md).

The driver has not run on real hardware.
