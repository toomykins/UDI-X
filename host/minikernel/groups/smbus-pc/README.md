# smbus-pc

The PC's SMBus through [`udi_i801`](../../../../drivers/udi_i801/PROVENANCE.md),
on x86-64 only: QEMU has `PIIX4_PM` and `ICH9-SMB` as fixed parts of its PC
boards and not in the RV64 and AArch64 binaries. Each board has eight
`smbus-eeprom` slaves. The launcher adds an `i2c-echo` and a BMC,
`smbus-ipmi`.

| Boot | Controller | Guest checks |
|---|---|---:|
| `smbus-pc` | PIIX4 on `pc`, polled | 11 |
| `smbus-pc.q35` | ICH9 on `q35`, interrupts. The guest first switches it off and to I2C mode, which the driver has to undo | 15 |
| `smbus-pc.smi` | ICH9 whose interrupts go to the firmware, so polled | 12 |
| `smbus-pc.corrupt` | As the first, with one wrong byte. Must fail | 1, and 1 failure |

`drive.py` works from outside. While the driver is idle it runs its own
transfers on the controller through QEMU's monitor, and it reads QEMU's trace
of the bus. The checks:

* Quick Command to 112 addresses finds the ten slaves. The trace shows one to
  each address. With interrupts there is exactly one
  per transfer, and the trace shows each acknowledged in the status register.
  It also shows the ICH9 semaphore given back after every read that took it.
* `drive.py` fills an EEPROM with a pattern. The guest reads all of it with
  Read Byte, Read Word and Receive Byte.
* ICH9: the same data in I2C reads of 3 to 256 bytes.
* The guest writes another EEPROM with Write Byte, Write Word and Block Write
  of 1, 2, 31 and 32 bytes. `drive.py` reads all 256 bytes and compares. The
  guest reads the blocks back with Block Read.
* A slave that announces blocks of 0, 33 or 255 bytes gives
  `UDI_STAT_DATA_ERROR`, and the next blocks are intact. QEMU's controller
  already turns the latter two into 0.
* The BMC answers an IPMI request with the identity from the command line.
* `i2c-echo` returns what it got. Every START, byte and STOP in the trace is
  as expected.
* Each protocol to an address without a slave gets `UDI_STAT_NOT_RESPONDING`.
* Bad sizes and addresses and unsupported shapes are refused.
* Nine requests queue up and the tenth gets `UDI_STAT_BUSY`.
* A transfer started by `drive.py` makes the driver answer `UDI_STAT_BUSY`.
* ICH9: transfers finish without INTx, by the timer, and with interrupts
  afterwards. A controller that no longer decodes its ports is noticed.
* Unbind during a transfer returns four requests, frees memory, restores the
  configuration and leaves the controller idle.
