# udi_aspeed_i2c

A driver for the I2C buses of ASPEED's management controllers: AST2400, AST2500,
AST2600 and AST1030. A controller has 14 or 16 buses. Each is a device of its own,
as in the device trees (`aspeed,ast2400-i2c-bus` and the same with 2500 and
2600). No published name for the AST1030's was found. Its registers are those of
the AST2600, so a device tree should name that one as a fallback.

## Sources

The code is original. Its frame, from bind to unbind, comes from
`udi_mv64xxx_i2c`, by the same authors. The hardware facts come from

* Linux 6.17's `i2c-aspeed.c`, device trees and binding, for the old registers,
* U-Boot's `ast2600_i2c.c` and its header (master branch, read in December
  2026), for the new registers, their clocks, and how they are switched on,
* QEMU 8.2.2's `hw/i2c/aspeed_i2c.c`, for the buffer and what the models do.

The new registers were compared with ASPEED's own drivers as well: `i2c-ast2600.c`
of its Linux 6.6 and `i2c_aspeed.c` of its Zephyr 3.7, read in December 2026.

ASPEED's datasheets were not at hand. No Linux, U-Boot or QEMU
code was copied.

## Interface

One `udi_gio` child per bus, with the operation in
[`../common/i2c/i2c_gio.h`](../common/i2c/i2c_gio.h), a draft of version 0.9. Every
shape of transfer is offered, up to 1024 bytes in all.

| Register set | | |
|---|---|---|
| 0 | the bus | always |
| 1 | its buffer of 32 bytes | for the new registers |
| 2 | the global registers of the controller, only read | for the new registers |

Open questions:

* Linux's binding knows sets 0 and 1. The global registers belong to the parent
  node, so today a host has to add set 2 itself.
* Whether I2C deserves its own metalanguage. A child stands for the whole bus,
  so drivers for two slaves cannot share it without a multiplexer above it.
* A device tree gives the speed of the bus as `bus-frequency` or
  `clock-frequency`. The platform bus reports only the latter, as
  `plat_clock_frequency`, which is meant for the input clock. The driver takes a
  value of up to 1 MHz as the bus speed, and more as the APB clock. What it is not
  told it takes as 100 kHz, and as an APB clock of 50 MHz, or 100 MHz on an
  AST2600. If the clock is slower than that, so is the bus.

## Behaviour

* **Old registers**, on all chips: one command and one interrupt for each step on
  the bus (START with address, byte, STOP). The chips' buffers and DMA are not
  used.
* **New registers**, on an AST2600 or AST1030: one command and one interrupt for a
  packet of START, address, up to 32 bytes and STOP.
* The switch between the two is one bit for all buses. The driver never changes it
  and works with what it finds. It refuses to bind if the new registers are on and
  sets 1 and 2 are not described. It also refuses new registers with the old clock
  divider and, if set 2 is described, old registers with the new one. None of the
  sources explains the timing register for these.
* The bus runs at the wanted speed or just below, up to 400 kHz.
* Without an interrupt for 53 to 106 ms at 100 kHz, longer on a slower bus, a
  transfer ends with `UDI_STAT_TIMEOUT`. After a timeout and any error except a
  refused byte the bus is reset, with a STOP first if the controller still has a
  transfer open. A refused byte ends in a STOP.
* Unbind returns all requests with `UDI_STAT_TERMINATED`, lets the running
  transfer finish and switches the bus off.
* The bind fails if the registers do not keep the timing, as in reset. Clocks,
  resets and pins are the platform bus's business.

## QEMU

* The buses of an AST2400 or AST2500 share one interrupt. The model lowers it as
  soon as one bus has nothing pending, even if another has. A host that uses the
  bare line and several buses at once can lose an interrupt, and the transfer then
  times out. The controller's status register is right, and a host should tell
  the buses apart with it, as Linux does.
* A packet with a refused byte ends without a STOP status if the command had
  none. The driver then resets the bus. According to Linux's and U-Boot's drivers
  the chips send the STOP by themselves.
* The slaves do not care whether the last byte of a read is acknowledged. The test
  therefore looks at the commands in QEMU's trace.

## Tests

`make check-qtest GROUP=aspeed-i2c` with QEMU 8.2.2: `aspeed.i2c-ast2400` on
`palmetto-bmc`, `-ast2500` on `ast2500-evb`, `-ast2600` on `ast2600-evb` and
`-ast1030` on `ast1030-evb`, the last two with both register modes, and four of
the `aspeed.i2c.bus` devices on each. See the
[test](../../tests/qtest/aspeed-i2c/README.md).

## Limits

* Never run on hardware. That a STOP is needed before a reset, and the state
  bits that say so in the new registers, are known from the model only.
* A packet may fill the whole buffer of 32 bytes. That works in the model, and the
  size fields allow it. ASPEED's Linux driver uses 16 bytes for each direction, and
  its Zephyr driver a quarter of what the device tree describes.
* No DMA, no slave mode, no 10-bit addresses, no PEC, no bus speeds above
  400 kHz.
* A slave that holds SDA low is not clocked free, although the chips have a
  command for it. All requests time out then.
* Arbitration loss, bus errors and wrong byte counts are only tested by injected
  register values. Nothing is retried.
* Not tested: a platform bus that refuses the bind or the interrupt, failed
  mappings, and an interrupt that comes just as the timer expires. The pause of 1 ms
  after a reset, for an interrupt still on its way, makes no difference in QEMU.
* The AST2700 has other addresses and is not in QEMU 8.2.2. Not supported.
