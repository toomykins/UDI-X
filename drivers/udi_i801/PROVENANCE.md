# udi_i801

A driver for the SMBus host controllers of two Intel south bridges: PIIX4
(PCI ID 8086:7113, on QEMU's `pc` boards) and ICH9 (8086:2930, on `q35`).

## Sources

The code is original. The register descriptions come from

* the Intel 82371AB (PIIX4) datasheet, order number 290562-001, sections 7.1,
  7.3 and the SMBus description,
* the Intel ICH7 family datasheet, sections 5.21 and 14.2. The ICH9 datasheet
  was not at hand. That ICH9 has the same registers was checked against Linux
  6.17's `i2c-i801.c` and QEMU,
* the Intel 6300ESB datasheet, order number 300641-004, chapter 12, for the
  interrupt enables, the INUSE_STS semaphore and BYTE_DONE,
* Linux 6.17's `i2c-i801.c` and `i2c-piix4.c`, for hardware facts only,
* QEMU 9.2's `hw/i2c/pm_smbus.c`, `smbus_ich9.c` and `hw/acpi/piix4.c`, for
  what the model does.

No Linux or QEMU code was copied.

## Interface

One `udi_gio` child per controller, with the operation in
[`../common/i2c/i2c_gio.h`](../common/i2c/i2c_gio.h). That header is meant for
all I2C controller drivers. It is a draft, version 0.9.

The driver translates a transfer into the SMBus protocol that puts the same
bytes on the wire:

| Transfer | PIIX4 | ICH9 |
|---|---|---|
| address only, 1 to 3 bytes out, 1 byte in | yes | yes |
| 1 byte out, then 1 or 2 bytes in | yes | yes |
| SMBus Block Write and Block Read, up to 32 bytes | yes | yes |
| 1 byte out, then 3 to 256 bytes in | no | yes |
| anything else | no | no |

Open questions:

* Whether I2C deserves its own metalanguage. A `udi_gio` child stands for the
  whole bus, so two drivers for two slaves cannot share it without a
  multiplexer above it.
* PIIX4 decodes its SMBus registers through a private base register, not a
  BAR. UDI 1.01 has no name for such a range. The driver asks for BAR 4, where
  ICH has them and PIIX4 has nothing, and the PCI bridge mapper has to
  provide it. The minikernel does. On another host the bind will fail.

## Behaviour

* ICH9 interrupts at the end of a transfer. Reads of 3 to 256 bytes are
  polled each millisecond, because the chip stops after every byte and the
  driver has to announce the last one. On hardware this makes them slow, about
  a millisecond per byte. If the firmware has directed the interrupts to
  itself (SMB_SMI_EN), everything is polled.
* PIIX4 is polled. Its interrupt can only be SMI# or IRQ 9, which are not the
  function's PCI interrupt.
* A transfer without progress for 200 ms is killed and gets
  `UDI_STAT_TIMEOUT`.
* The driver enables the ICH9 controller and switches off its I2C_EN mode. It
  restores the configuration at unbind. PIIX4 must have been set up by the
  firmware.
* If the controller is busy with somebody else's transfer the request gets
  `UDI_STAT_BUSY`. The ICH9 semaphore (INUSE_STS) is released after use but
  not respected, as firmware may leave it taken. The interrupt handler gives
  it back too when its read of the status has taken it.
* Unbind returns all requests with `UDI_STAT_TERMINATED` and lets the running
  transfer finish.

## Tests

`make check-smbus-pc` and `make check-smbus-pc-timeout` on x86-64 with QEMU
8.2.2, machines `pc` and `q35`. The slaves are QEMU's `smbus-eeprom`,
`i2c-echo` and `smbus-ipmi`. See the
[test](../../host/minikernel/groups/smbus-pc/README.md).

Differences of the model from the datasheets that the driver allows for:

* An I2C read ends without BYTE_DONE for its last byte. Hardware sets it
  first and INTR after it is acknowledged. The driver takes both.
* Without INTREN the transfer runs when the status is read for the first time.

## Limits

* Never run on hardware.
* Untested: arbitration loss, a slave that stretches the clock or refuses a
  data byte (the model never reports these), SMBALERT#, an interrupt line
  shared with another active device, controllers that vanish during a
  transfer, and a timeout while ICH9 uses interrupts.
* No PEC, Process Call, Block Process Call, 10-bit addresses, SMBus slave mode
  or Host Notify, and no plain I2C writes of more than three bytes.
* On PIIX4 the function also holds the ACPI power management registers. A
  driver for those could not bind to it at the same time.
* Later ICH and PCH parts are not matched. The VIA relatives in QEMU
  (`vt82c686b-pm`, `vt8231-pm`) exist on MIPS and PowerPC boards only and are
  not covered.
