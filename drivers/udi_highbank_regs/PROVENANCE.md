# udi_highbank_regs

A driver for the system registers of the Calxeda ECX-1000 ("Highbank") and ECX-2000
("Midway"), `compatible` `calxeda,hb-sregs`: clocks, power-off and reset.

## Sources

The code is original. Hardware facts come from reading these GPL sources. No code was
copied.

| Source | Facts |
|---|---|
| Linux 6.17.7 `drivers/clk/clk-highbank.c` | PLL and divider registers, the order of the steps for a new rate, the range of the PLLs |
| Linux 6.17.7 `arch/arm/mach-highbank/sysregs.h`, `system.c` | The power register |
| Linux 6.17.7 `arch/arm/boot/dts/calxeda` | Addresses, the tree of the clocks, the reference of 33.333 MHz |
| QEMU `hw/arm/highbank.c` | What the model does, checked by running QEMU 8.2.2 |

The chips' manuals are not public and were not available.

## Interface

Children of one device on the platform bus (register set 0):

* Four slots for consumers of `udi_x_clk` (0.91, a draft). `plat_clock_frequency` is the
  reference, 33.333 MHz if it is missing. The clocks have the numbers in
  [`highbank_clocks.h`](highbank_clocks.h).
* One `udi_gio` child with the operations of
  [`syscon_power_gio.h`](../udi_syscon_power/syscon_power_gio.h), a draft: off and
  reset, but not fail.

Open questions:

* The device tree gives each clock a node of its own below the registers, without a
  number. The numbers here are ours. A platform that builds the grants from the tree
  needs a rule for this.
* A chip acts on the power register only when all CPUs sleep, says Linux. A driver cannot
  arrange that, and the interface cannot say that the word is written and the host's
  turn has come. QEMU acts at once.

## Behaviour

* Rates come from the registers, without their fraction. A rate that does not fit into 32
  bits is reported as 0, unknown. A new rate is the highest whose whole number is not above
  the one asked for.
* The SD/MMC clock and its PLL can be set, turned on and off. The PLL runs while
  somebody holds either. The others belong to CPUs and memory: they can be held, which
  has no effect, and not changed.
* A new factor for the PLL takes bypass, reset, and up to 10 ms for the lock. If it does
  not lock, the output stays the reference and the request fails. The next request
  waits for the lock again.
* Nothing is written before a consumer asks for it.
* A power request writes one word. If the machine still runs after a second, the
  driver withdraws it with the word that Linux defines for this, and answers with
  `UDI_STAT_NOT_RESPONDING`. So does an unbind. Reset is the hard one of two kinds.

## Tests

`make check-qtest GROUP=highbank-regs` with QEMU 8.2.2, on `highbank` and `midway`. See the
[test](../../tests/qtest/highbank-regs/README.md).

## Limits

* Not run on hardware. In the model the registers have no effect on any clock.
* Linux is of two minds about the SD/MMC divider: it reads the field as one less than half of
  the divisor, and writes it as half of it. This driver always uses the first. If the
  second is right, the clock runs up to twice as fast as asked for. Measure it before
  relying on it.
* The PLLs have an input divider (bits 12:8) that Linux defines and does not use in its
  rates. Nor does this driver.
* Suspend, the per-CPU power registers and the other registers of the block are not
  driven. Among these are the ones at 0x00 to 0x20 with which Linux makes the DMA of
  the Ethernet, SATA, SD/MMC and PL330 controllers coherent (`arch/arm/mach-highbank/highbank.c`).
  Whoever sets up the platform has to write them.
* Not tested: more than four requests of one consumer at a time, a consumer that dies
  without a detach, a request with reserved flags, and a register access that fails.
