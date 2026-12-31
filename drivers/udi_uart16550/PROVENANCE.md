# udi_uart16550 provenance

Original code for this port (BSD 3-clause).  Written from:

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

## Memory-mapped UARTs

`make check-qtest GROUP=uart16550-mmio` runs the driver against QEMU 8.2.2's
`serial-mm` and `mchp.pfsoc.uart` on nine boards: strides of 1, 4 and 8 bytes, 8-
and 32-bit access, both byte orders. The 13 further registers of the PolarFire
UART are not used. QEMU's `hw/char/mchp_pfsoc_mmuart.c` was read for their
number and addresses.

## PCI cards with several ports

`pci-multi.txt` binds QEMU's `pci-serial-2x` (1b36:0003) and `pci-serial-4x`
(1b36:0004). The facts come from QEMU's `docs/specs/pci-serial.rst`: 16550As
of 8 registers each, one after the other in I/O BAR 0, and one INTA. QEMU's
`hw/char/serial-pci-multi.c` was read to confirm that INTA is the OR of the
ports' interrupts. No code was taken from it.

* One region serves the card, with one state block per port. Each port is a
  child with its number in `address_locator`.
* The interrupt preprocessing reads every IIR, sets IER to 0 on each port
  with something pending, and reports the ports as a bit mask. If there is
  none, the interrupt is left to the other devices on the line.
* A port that fails the loopback test is left out. The card binds if at least
  one port answers. It is refused if a missing port's IIR reads as a pending
  interrupt, because the preprocessing would then claim every interrupt.
* `multi_cards[]` in `uart.c` gives the number of ports per PCI ID. Real
  multiport cards often have other register layouts, clocks or
  interrupt registers. None is listed.

Tested with QEMU 8.2.2 on x86-64 (`pc` and `q35`), RV64 and AArch64 (`virt`)
by the drop-in group
[`uart16550-multi`](../../host/minikernel/groups/uart16550-multi/README.md).
Missing ports, and the refused card, were only tried by changing the driver
for a moment, as QEMU's cards always have all their ports. The platform bus shares the reworked bind and
unbind code, and in this tree it is only compiled.
