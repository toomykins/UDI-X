# udi_xilinx_spi provenance

Original UDI-X code under BSD-3-Clause. The queues, the steps of a transfer, bind and
unbind are those of this project's udi_sifive_spi. The registers, the PIO lists, the
bursts, the FIFO detection and the reset are new.

The hardware facts are from the register header of Xilinx' bare-metal driver
(`xspi_l.h`, MIT) and from Linux
(`drivers/spi/spi-xilinx.c` and its binding: the names, and that the end of the
transmit FIFO is not the end of the last byte). `hw/ssi/xilinx_spi.c` of QEMU was read
to learn what the model does. No code was taken from any of them. Xilinx' data sheets
(DS570, PG153) were not available, so nothing here has been compared with them.

## Supported

`xlnx,xps-spi-2.00.a`, `xlnx,xps-spi-2.00.b` and `xlnx,axi-quad-spi-1.00.a` as a master
with one data line each way. The operations are in
[spi_gio.h](../common/spi/spi_gio.h): modes 0 to 3, words of 8, 16 and 32 bits, HOLD,
NO_CS, and 8 requests in each child's queue. The platform provides:

- Register set 0, at least 0x74 bytes, 32-bit accesses. `plat_big_endian` if the bus
  is big-endian.
- `xilinx_spi_hz`: the SPI clock, which is the core's clock divided by its SCK ratio. A
  device tree has neither, so this is for the board's description to say. The driver
  does not bind without it.
- Interrupt 0. Without it the driver looks at the core when a burst should be over.
- `spi_num_cs` (`xlnx,num-ss-bits`), 1 to 8, and `spi_cs<N>_compatible` and
  `spi_cs<N>_max_hz` for the devices.
- `xilinx_spi_bits` (`xlnx,num-transfer-bits`) if it is not 8. The driver then refuses
  the core.

## Limitations

- One clock. A device or a request that asks for a slower one is answered with
  NOT_UNDERSTOOD, a faster one gets this one.
- LOOP is refused, as whether a core has it cannot be read.
- Between two bursts of a FIFO the clock pauses. The chip select stays active.
- Bind and unbind reset the core. What firmware had set up is not put back.
- Dual and quad mode, the slave mode, and the memory window of AXI Quad SPI are not
  used.
- SUSPEND does nothing.

## Tests

`make check-qtest GROUP=xilinx-soft`, QEMU 8.2.2, `petalogix-ml605` in both byte orders. Its
[README](../../tests/qtest/xilinx-soft/README.md) lists the checks and what the model
does differently.

Untested: real hardware, more than one byte on the wire at a time of an interrupt (the
model's bursts take no time), and FIFOs of 1 and 16 bytes other than injected ones.
