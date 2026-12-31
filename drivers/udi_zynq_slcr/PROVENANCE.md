# udi_zynq_slcr

A driver for the system level control registers (SLCR) of the Xilinx Zynq-7000,
`xlnx,zynq-slcr`: clocks, reset lines and the reset of the chip.

## Sources

The code is original. The skeleton, one queue of calls and four children for each
service, follows this project's `drivers/udi_sifive_prci`. The hardware facts come from

* Linux 6.17's `drivers/clk/zynq/clkc.c`, for the clocks, their numbers and their registers and
  bits, its device tree binding `zynq-reset.txt` for the reset lines, and `zynq-7000.dtsi`,
* QEMU's `hw/misc/zynq_slcr.c`, for the other registers and what the model does.

No Linux or QEMU code was copied.

Xilinx's manuals, UG585 for the registers and DS187 for the range of PS_CLK, were not at hand. The
range, 30 to 60 MHz, is from memory. Compare the driver with both before it is used on hardware.

## What the platform has to provide

* Register set 0, at least 0x308 bytes, 32-bit accesses.
* `plat_clock_frequency`: PS_CLK, 30 to 60 MHz.

## Interface

* Four children `x_clk_slot` for `udi_x_clk` and four `x_reset_slot` for `udi_x_reset`, both
  0x091 drafts, one for each consumer. A grant has one cell, the number in the bindings: 48
  clocks, and 40 reset lines numbered 32 * register + bit.
* A `udi_gio` child of type `power` with the operations of
  [`../udi_syscon_power/syscon_power_gio.h`](../udi_syscon_power/syscon_power_gio.h). It can
  reset, and nothing else.

| Clocks | Consumers can |
|---|---|
| 0 to 9 and 45: PLLs, CPU, memory, DCI, watchdog | read the rate |
| 10 to 26: devices and the programmable logic | read, set the rate, switch |
| 27 to 44: the bus side of the devices, 47: that of the debugger | read, switch |
| 46: trace | read, set the rate, switch |

The lines for the whole chip, the memory, the interconnect and the on-chip memory can only be read.

Open question: an operating system also wants the rates of the CPU's clocks changed, and
drivers told. The drafts have no such notice.

## Behaviour

* Nothing changes at bind.
* The registers are unlocked for each write, and locked again if they were.
* SET_RATE keeps the source and finds the dividers for the highest rate that is not above the
  one asked for. Rates have no fraction, so the clock may be less than 1 Hz above it. It is refused while another consumer holds the clock or one with the same
  dividers, such as the other UART's.
* A clock stops, and a line is asserted, when its last holder lets go, detaches or is gone.
* The rate is 0, unknown, for a clock from a pin or the programmable logic.
* Each write is read back. If the register did not take it the request fails and holds nothing.
* The clocks for the programmable logic have no enable bit. The driver uses the
  counter that stops them.
* Before the reset of the chip it clears bits 24 to 27 of the reboot status, as Linux does,
  since some boot ROMs stop at them. If the chip still runs a second later, the request fails.

## Tests

`make check-qtest GROUP=zynq-slcr` with QEMU 8.2.2, `xilinx-zynq-a9`. See the
[test](../../tests/qtest/zynq-slcr/README.md).

## Limits

* Never run on hardware.
* In QEMU only the clocks of the two UARTs and the reset of the chip have an effect. All
  others were compared with the registers and with rates worked out by hand.
* Not tested: more requests of one consumer than the four it may have at once, a platform bus that
  refuses the bind, and failed allocations.
* Pin multiplexing, the boot mode, the OCM mapping and the level shifters are not offered.
* The source of a clock cannot be chosen, and PLLs are not programmed.
