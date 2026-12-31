# udi_m48t59

A driver for 8 KiB battery-backed RAMs: ST's M48T59 and M48T08 (first Mostek's
MK48T59 and MK48T08), whose last bytes are a clock, and the DS1225Y of Dallas,
which has no clock.

## Sources

The code is original. No QEMU or Linux code was copied.

| Source | Used for |
|---|---|
| ST data sheets M48T59/Y/V (November 2004) and M48T08/M48T08Y/M48T18 | Register map, READ, WRITE and STOP bits |
| QEMU `hw/rtc/m48t59.c` and `m48t59-isa.c` (MIT) | The four I/O ports of the PReP machine, and the model's differences below |
| QEMU `hw/nvram/ds1225y.c` (MIT) | Size and access width. The data sheet was not read |
| QEMU `hw/sparc/sun4m.c`, `hw/sparc64/sun4u.c`, `hw/mips/jazz.c`, `hw/ppc/prep.c` | Addresses, and Sun's base year 1968 |
| Linux `drivers/rtc/rtc-m48t59.c`, `arch/sparc/kernel/time_32.c`, `time_64.c` (GPL-2.0) | Facts only: Sun's names for the chips |

## Interface

The parent is the draft platform bus. Register set 0 is the chip, at least
0x2000 bytes, or with a size of 4 the ports of a PReP machine: address low,
address high, unused, data.

| `compatible` | Chip | Years |
|---|---|---|
| `mk48t59`, `mk48t08` | In Sun workstations | Register counts from 1968: 1968 to 2067 |
| `st,m48t59`, `st,m48t08` | Elsewhere | Last two digits: 1970 to 2069 |
| `dallas,ds1225y` | DS1225Y | |

Child 0 is the clock, a `udi_x_rtc` provider (draft). Child 1 is the RAM below the
registers, a sized `udi_gio` provider with the standard READ and WRITE at any offset
and `gio_type "nvram"`. A write is read back, and a byte that did not change gives
`UDI_STAT_DATA_ERROR`.

Open questions:

* `gio_type "nvram"` is a name of this driver. UDI 1.01 defines none for such RAM.
* The `st,` and `dallas,` names, and the year they imply, are a draft convention.
  A SPARCstation gives the chip's name in the `model` property, which its platform bus
  would have to offer as `compatible`.
* Port access is chosen by the size of the register set. No machine description
  that names it was found.

## Behaviour

* The clock is refused unless its control register keeps the READ bit and
  releases it, which plain RAM would do too. That happens again at each reading. Nothing short of a write would
  show whether a DS1225Y is present, so that one always binds.
* A time that was set is read back, and an error if it is more than 5 seconds off.
* Setting the time clears the STOP, frequency test and century enable bits. The
  calibration is kept. A stopped clock or an impossible date is marked invalid.
* The weekday is calculated. 1 is written for Sunday.
* 512 bytes of RAM are moved at a time, with a timer in between. Unbind ends
  the requests that are left with `UDI_STAT_TERMINATED`.

## Limits

* **No alarm and no watchdog** of the M48T59, and so no interrupt. QEMU 8.2.2
  cannot show that they work. An alarm 10 seconds ahead raised the interrupt within a
  millisecond, only as a pulse, and the alarm flag (0x1ff0 bit 6) was still 0 after
  16 seconds. The driver does not touch the registers 0x1ff0 to 0x1ff7.
* The battery flag of the M48T59 is not reported.
* The M48T08's data sheet recommends to write the STOP bit to 1 and then 0 at the first
  start. The driver only writes 0.
* The M48T02 (2 KiB) is not supported. No machine of this QEMU has one.

## Tests

`make check-qtest GROUP=m48t59` with QEMU 8.2.2, on `sun4u` (`sysbus-m48t59`), `SS-5`
(`sysbus-m48t08`), `40p` (`isa-m48t59`) and `magnum` (`ds1225y`). See the
[test](../../tests/qtest/m48t59/README.md). It has not run on hardware.

Differences between QEMU's model and the chip that the driver has to live with:

* The registers are not held while the READ bit is set. The driver reads the seconds
  twice.
* Each register that is written takes effect at once, and 31 February becomes 3
  March. The driver writes the day as 1 before the month.
* The clock goes on while the registers are written. The driver writes the seconds as 0
  first and with their value last, so that no minute is carried in between.
* The WRITE bit has no effect and always reads as 1.
* Bit 4 of the calibration reads as 1 and its sign as 0 after any write.
