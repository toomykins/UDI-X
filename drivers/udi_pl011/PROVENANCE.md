# udi_pl011 provenance

Original code for this port (BSD 2-clause).  Written from:

- ARM PrimeCell UART (PL011) Technical Reference Manual, ARM DDI 0183
  (public): the register map (UARTDR, UARTRSR/UARTECR, UARTFR,
  UARTIBRD, UARTFBRD, UARTLCR_H, UARTCR, UARTIFLS, UARTIMSC, UARTRIS,
  UARTMIS, UARTICR, UARTPeriphID0-3, UARTPCellID0-3), the error bits
  UARTDR carries with each received character (FE, PE, BE, OE) and
  UARTRSR's (OE set at the overrun itself, cleared by any UARTECR
  write), the reserved bits that read as zero, the baud divisor
  (BAUDDIV = UARTCLK / (16 x baud), the fraction as round(64 x f) in
  UARTFBRD, IBRD 1..65535 and FBRD 0 when IBRD is 65535), the rule that
  a UARTLCR_H write latches UARTIBRD and UARTFBRD, the UARTLCR_H fields
  (BRK, PEN, EPS, STP2, FEN, WLEN, SPS stick parity), the UARTCR bits
  (UARTEN, TXE, RXE, DTR, RTS, RTSEn, CTSEn; DTR/RTS/CTS/DSR/DCD/RI bits
  are the complements of the active-low pins), the recommended UARTCR
  programming sequence (disable, wait for the end of the current
  character, flush the transmit FIFO by clearing FEN, reprogram,
  enable), the FIFO trigger levels, how each interrupt source is set
  and cleared (including the receive timeout and the transmit interrupt
  that fires on the FIFO passing through its level), and the
  PrimeCell identification values (part 0x011, designer 0x41, revision
  in UARTPeriphID2[7:4]; PCellID 0xB105F00D; r1p5 has 32-entry FIFOs).
- The BCM2835 ARM Peripherals document (Broadcom) for the Raspberry Pi
  1's UART0: a PL011 at bus address 0x7E201000 (ARM 0x20201000) with
  16-entry FIFOs and the modem-control inputs other than CTS not
  brought out.
- The device-tree facts in the test fixture's `bcm2835-rpi1.dts`: the 0x200-byte `reg`, interrupt `<2 25>`, the fixed 48 MHz
  UART clock.
- This project's `meta/serial/udi_x_serial.h`,
  `meta/platform/udi_x_platform.h` and `drivers/udi_uart16550` (same
  project, same authors): the io engine, the receive ring, flow
  control, the control-request state machine and the bridge/provider
  skeletons are carried over from the 16550 driver and adapted.

No code was taken from Linux, any BSD, QEMU or any other PL011 driver.

QEMU (`hw/char/pl011.c`, v8.2.2) was not read, neither while writing
the driver nor while testing it.  What the tests depend on was found by
running QEMU: the `virt` machine's PL011 answers with PeriphID
0x00141011 (revision 1, 16-entry FIFOs) and raspi1ap's is the same model
behind a 4 KiB region whatever the device tree says; and (from a
debugger backtrace of a hung test, `qemu_chr_write` sleeping in a
UARTDR write) QEMU writes each transmitted byte to its chardev
synchronously, blocking while the socket is full.  That last fact
changed the test harness's main loop (it drains the far end after every
interrupt dispatch) and made the driver stop writing after one batch
until the TX interrupt or the tick, instead of looping over the whole
queue inside one region call (better on real hardware too).

## Public test

`make check-qtest GROUP=pl011` runs this driver against the model of QEMU 8.2.2.
In the full source, `tests/qtest/pl011/README.md` lists the checks and what the model
leaves out. `make check-plat-pl011-arm64` runs it in a
[guest](../../host/minikernel/groups/plat-pl011/README.md) on the `virt` board, and the
group [`plat-pl011-secure`](../../host/minikernel/groups/plat-pl011-secure/README.md)
runs two of them at once.

The Luminary (Stellaris) variant has PeriphID 0x01180011, found by reading the
registers of QEMU's `lm3s6965evb`, and FIFOs of 16. The driver takes it as a
PL011 and logs its revision as r1p1. It has no modem lines.
