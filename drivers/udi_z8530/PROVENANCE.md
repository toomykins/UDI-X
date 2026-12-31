# udi_z8530 provenance

A driver for the Zilog Z8530 serial communications controller (SCC) and its
successors Z85C30 and Z85230 (ESCC) in asynchronous mode. Each of the two
channels is a `udi_x_serial` port. On a Sun, the chip with the property
`keyboard` provides a `udi_x_input` keyboard and mouse instead.

| `compatible` | Board | Registers |
|---|---|---|
| `zs` | sun4m workstations. The PROM names the node so, it has no `compatible` | 8 bytes, every second one |
| `escc` | Power Macintosh, in the mac-io chip | 0x40 bytes, every 16th one |
| `apple,quadra-scc` | Macintosh Quadra | 8 bytes, every second one |
| `next,scc` | NeXT computers | 4 bytes |

The last two boards have no firmware tables, and these names are ours.

## Origin of the code

Original code of this project, BSD-3-Clause. The queues, control requests and
management of a port follow this project's other serial drivers
([`udi_cadence_uart`](../udi_cadence_uart/PROVENANCE.md) and the multi-port
IP-Octal driver), those of the keyboard follow
[`udi_pl050`](../udi_pl050/PROVENANCE.md). The register access, the interrupt
handling and `sun_input.c` are new.

## Hardware facts

* Linux 6.17.7 (GPL, read for facts): `drivers/tty/serial/sunzilog.c` and
  `pmac_zilog.c` for registers, commands, clocks, the wiring of the modem inputs,
  the property `keyboard` and the zero character after a break.
  `suncore.c` for the rates of a Sun mouse, `drivers/input/keyboard/sunkbd.c` for the
  commands and key codes, and `drivers/input/mouse/sermouse.c` for the packets.
* NetBSD's `zs.c` for `macppc`, `mac68k` and `next68k` (BSD, read for facts):
  the rate generator runs from the RTxC pin on a Macintosh, where PCLK has another
  frequency, and from PCLK on NeXT. On NeXT CTS is not inverted.
* The usages of the keys are those of this project's other keyboard drivers and,
  for the keys only a Sun has, those that Linux maps to the same keys.
* Zilog's manual could not be downloaded and was not consulted. What the
  sources above do not show is from general knowledge of the chip: the
  recovery time (2 us are kept between accesses), the order of the set-up, and
  the highest clock of a Z85230. Check these with the manual before relying on
  them on real hardware.
* QEMU (GPL and MIT, read for facts): `hw/char/escc.c` for the behaviour of the
  model, and the machines for addresses, register spacing and interrupts.

## Behaviour

* The handler reads the pending interrupts from RR3 and masks both channels by
  WR1. The model ignores the master interrupt enable, and it updates its
  interrupt only at the data register and at two commands. So every list ends
  with Reset Highest IUS on both channels, which should be harmless on a real chip.
* A break does not show in the model's RR3, and is found in RR0. Its interrupt
  is off until a 20 ms timer sees the end. While a break lasts, the handler also
  claims interrupts of another chip on the same line, such as a Sun's second one.
  An environment must therefore call every handler of a shared line, as those of
  this project do.
* That timer also covers lost interrupts and a node without one.
* The clock of the rate generator is `plat_clock_frequency`, or 4.9152 MHz on a Sun and 3.6864 MHz
  elsewhere, from 3.5 to 20 MHz. A rate that would be more than 3 % off is refused,
  and so is a chip whose clock does not give 9600 baud.
* The keyboard is reset at bind and asked three times. One that is plugged in
  later announces itself and gets its LEDs back.
* A mouse does not tell its rate. The driver starts at 4800 baud and goes on to
  9600, 1200 and 2400 after framing errors or breaks.

## Tested

`make check-qtest GROUP=escc`, QEMU 8.2.2, on `SS-5`, `LX`, `mac99`, `g3beige`,
`q800` and `next-cube`. The [README](../../tests/qtest/escc/README.md) lists the
checks and what the model leaves out. No real board has run this driver.

## Limits

* The highest rate is the clock / 64: 76800 baud on a Sun, 57600 on the others.
  115200 and 230400 baud on a Power Macintosh need the clock without the
  generator, which is not done.
* 5 to 8 bits, no mark or space parity. No synchronous modes, no DMA, no
  infrared or modem features of the mac-io chip.
* The deeper FIFOs of the Z85230 work with their defaults. They are not detected.
* RTS/CTS flow control is done by the driver, not the chip. After CTS goes off,
  the characters in the chip are still sent.
* On NeXT, DCD is reported as the chip has it. Whether the board inverts it was
  not found out. The SYNC input of a Macintosh, which Linux reports as DSR, is
  not used.
* The clocks and power of the mac-io chip must be on.
* The keyboard's layout number, bell and click are not used.
