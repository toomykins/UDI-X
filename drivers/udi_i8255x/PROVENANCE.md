# udi_i8255x

A `udi_nic` driver for Intel's PRO/100 Ethernet controllers, the 8255x
family: 82557, 82558, 82559, 82559ER, 82550, 82551, 82562 and the LAN
controller of the 82801 (ICH). One driver serves them all.

## Sources

The code is original. The hardware interface is Intel's, described in the
*8255x 10/100 Mbps Ethernet Controller Family Open Source Software Developer
Manual*. Intel's server refused the document while this was written, so the
facts were taken from these instead:

* FreeBSD `sys/dev/fxp/if_fxpreg.h` and `if_fxp.c` (BSD-2-Clause):
  registers, command blocks, the bytes of the configure command, the
  EEPROM's layout.
* Linux 6.17 `drivers/net/ethernet/intel/e100.c` (GPL): the order of the
  reset, the default configure bytes and what differs between generations.
* QEMU 9.2 `hw/net/eepro100.c` and `hw/nvram/eeprom93xx.c` (GPL): what the
  test device does.

Only facts were used. No code was copied from any of them. The driver
contains no microcode and loads none.

## How it works

* Registers through BAR 0. Frames are copied to and from 48 buffers in the
  chip's simplified mode: 32 receive, 16 transmit.
* The station address and the PHY's address come from the EEPROM. The driver
  refuses a bad checksum, a group address, and boards without an MII PHY.
* Up to 16 frames go to the chip as one list with one interrupt at the end.
  The driver uses neither suspend nor resume.
* Multicast by the chip's hash of up to 64 addresses. With more it receives
  all multicast frames. Address changes, promiscuous and all-multicast mode,
  counters, disable and enable work while traffic runs.
* The chip gets up to 2 ms to accept a command before the next one.
* A half-second timer reads the link state and the chip's counters, and
  catches up if an interrupt is lost.
* A command list that takes two seconds, or a chip that stops answering,
  leads to a reset. If that does not help, the link is reported down and the
  driver tries again every two seconds.
* A frame in the chip is lost in a reset and counted as discarded.

One thing to know when changing it: each PHY access sets an event bit,
although no interrupt was asked for. In QEMU this bit keeps the interrupt line
asserted after the next real event unless it is acknowledged too.

## Tests

`make check-i8255x`, `make check-i8255x-rv64` and `make check-i8255x-arm64`
with QEMU 8.2.2: `i82557a`, `i82557b`, `i82557c`, `i82558a`, `i82558b`,
`i82559a`, `i82559b`, `i82559c`, `i82559er`, `i82550`, `i82551`, `i82562` and
`i82801`. See the [test](../../host/minikernel/groups/i8255x/README.md).

`make check-qtest GROUP=i8255x` runs `i82559c` on `pc`, `i82551` on `sun4u`
and `i82557b` on `g3beige`, the last two big-endian machines. It also makes the
chip slow to accept commands and, by misread registers, lets the driver refuse
a missing chip, EEPROM or PHY, a bad checksum and a group address. Nothing is
left allocated. See the [test](../../tests/qtest/i8255x/README.md).

## Limits

* Never run on real hardware. QEMU's model executes a command list at once,
  has one PHY that is always linked at 100 Mb/s full duplex, and never
  reports a collision, an underrun or a damaged frame.
* The manifest matches 8086:1229, 8086:1209 and 8086:2449 only. Later ICH
  chips and some 82562 boards have other IDs. Known errata of single
  revisions (such as the receive lock-up of early 82557 at 10 Mb/s, and the
  ICH's trouble with commands at 10 Mb/s half duplex) are not worked around.
* The PHY negotiates by itself. The driver never changes its settings.
* No checksum offload, VLAN handling, flow control, wake-up or MSI.
* QEMU 9.2's source writes a frame's status before its length and data, against
  the order that the chip keeps and the driver relies on. A guest that looks
  at that very moment could take an incomplete frame. This was not seen in
  90,000 frames on three architectures.
* Untested for lack of a way to cause them in QEMU: a cable that is pulled, a
  serial PHY, 10 Mb/s and half duplex, an EEPROM of 256 words, frames that the
  chip reports as damaged, and a bridge that refuses the driver.
