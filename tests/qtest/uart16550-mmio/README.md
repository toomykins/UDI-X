# uart16550-mmio

[`udi_uart16550`](../../../drivers/udi_uart16550/PROVENANCE.md) on memory-mapped
UARTs, QEMU's `serial-mm` and `mchp.pfsoc.uart`. The test holds the other end of
each line.

| Case | UART | Stride, access | Interrupt from |
|---|---|---|---|
| `ppce500`, `ppce500-serial1` | both of the board, `ns16550` | 1, 8 bits | MPIC |
| `ast2600-evb` | UART5 and UART1 together | 4, 32 bits | GIC |
| `ast2500-evb` | UART5 | 4, 32 bits | VIC |
| `icicle` | MMUART0 and 1 of a PolarFire SoC together | 4, 32 bits | PLIC |
| `orangepi-pc` | UART0, `snps,dw-apb-uart` | 4, 32 bits | GIC |
| `loongarch` | that of `virt` | 1, 8 bits | PCH PIC |
| `or1k` | that of `virt` | 1, 8 bits | the UART's output |
| `petalogix-ml605` | the board's | 4, 32 bits | the UART's output |
| `malta` | the one on the CBUS | 8, 32 bits, big-endian | the UART's output |

    make check-qtest GROUP=uart16550-mmio

* Five line settings give the right divisor and line control. Four impossible
  ones are refused and change nothing.
* 6000 bytes go each way at once, on two UARTs at the same time where the case
  has two, and are compared. The driver's counters agree. Interrupts arrive, and
  input does not wait for the driver's timer.
* Framing, parity, break and overrun errors, injected into the line status, are
  reported and counted. A break of 100 ms sets and clears its bit.
* An unbind with data still to send ends every request and turns the interrupts
  off.
* `icicle`: the 13 registers that a PolarFire UART has besides a 16550 keep their
  values.

Two UARTs also show that the driver's control block for the bus has room for an
answer that has to wait. It had not, and the sanitizer stopped the test.

`make check-qtest-faults GROUP=uart16550-mmio` changes a byte in each direction,
writes to one of the PolarFire registers and withholds the interrupts. Each run
must fail.

The models have no baud rate and, but for injection, no line errors. The clocks
are plausible values, as QEMU ignores them. Both UARTs of `ppce500` share an
interrupt, and QEMU connects them without combining the levels, so that one can
clear the other's. The test uses one at a time. Modem lines are not tested.
