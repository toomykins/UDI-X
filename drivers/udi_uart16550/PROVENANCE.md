# udi_uart16550 provenance

Original code for this port (BSD 2-clause).  Written from:

- National Semiconductor PC16550D UART with FIFOs datasheet, and the
  INS8250A / NS16450 datasheets: register map and DLAB, IER, IIR
  (priorities, how each source clears, bits 7:6 for the FIFO), FCR,
  LCR, MCR (loopback, OUT2), LSR, MSR (deltas), the loopback mirror of
  the modem outputs, the scratch register (absent on the 8250).
- TI TL16C550C and TL16C750 datasheets: the 16750's 64-byte FIFO (FCR
  bit 5, written only while LCR bit 7 is set; IIR bit 5).
- The IBM PC convention that OUT2 gates the UART interrupt onto the
  bus, and the 1.8432 MHz clock (divisor = 115200 / baud).
- This project's meta/serial/udi_x_serial.h and drivers/udi_atl1e /
  udi_uhid (same project, same authors) for the bridge and provider
  skeletons.

No code was copied from Linux, any BSD, QEMU or any other serial
driver.  The host model was written by a
separate author from the datasheets who did not read this driver, and
this driver was written without reading the model.

## Tegra20 runtime handoff

The AC100 Linux tree's tegra20.dtsi and tegra20-paz00.dts identify the
UARTs. The register access choice follows the hardware configuration
in drivers/tty/serial/8250/8250_tegra.c (UPIO_MEM32 and shift 2).
The local U-Boot ns16550 driver also supports byte accesses. The UDI
binding uses little-endian 32-bit accesses at four-byte spacing.
The recorded Linux boot's base_baud of 13500000 corresponds to a
216 MHz input. The board must report the live input clock.

For Paz00 UARTA, the kernel owns polled TX until handoff. The current
uniprocessor paz00_release clears writer ownership before its bounded
TEMT check. The integration owner must retain the successful return
(r0 = 1) before offering the device. A repeated call after ownership
was cleared returns zero. Failure or missing evidence defers binding.
UARTA uses SPI 36 (GIC INTID 68). UARTC is separate.

After release, driver PIO entry zero independently reads LCR and LSR. Binding defers if DLAB is set, TEMT is clear or LSR reads all
ones. The fixed compatible skips the PC loopback, scratch and FIFO
detection writes. The driver uses conservative 16-byte transmit bursts.
The platform owner supplies enabled clocks, reset release and routing.
No DMA or DesignWare USR access is required.

The tegra cases in run-dt-tests.sh exercise this policy over QEMU's
Orange Pi 16550 model. They do not validate actual Tegra FIFO behaviour,
break handling, clock routing or pad access.
