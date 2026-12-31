# parport

[`udi_parport`](../../../drivers/udi_parport/PROVENANCE.md) on the memory-mapped
port of `B160L`, a big-endian HP PA-RISC workstation. QEMU writes what the
printer gets to a file, which the test compares.

    make check-qtest GROUP=parport

| Case | |
|---|---|
| `print` | Writes of 1 to 3000 bytes arrive unchanged, with exactly one interrupt for 16 bytes and without the help of the timer |
| `errors` | The status register reports no paper, off line, a fault or busy, by injection. The write ends after 1 or 30 seconds, and so does the one behind it. The interrupt is off afterwards. A short fault is waited for. If the paper runs out in the middle, the driver's counter is the size of the file. |
| `lost-interrupts` | Every other interrupt is lost, and the driver goes on using them. Then none gets through: it changes to its timer after four in a row. All data arrives |
| `polled` | The same port, declared without an interrupt |
| `unbind` | Three writes are terminated while the printer is busy and the driver leaves the port idle. A port that does not read back its data or control register is refused, without a leak. It works again after another bind |
| `stray-interrupts` | An interrupt is refused while the port's own is disabled, and claimed once, and then disabled, while it is enabled. A printer that gets ready just before the interrupt is enabled does not cost a timer period |

`make check-qtest-faults GROUP=parport` changes a bit of the expected text,
keeps back the interrupts, and leaves paper in the printer that should be out
of it. The checks must fail.

QEMU connects the port to input 8 of the LASI chip, which on the real machine
belongs to the network controller. The description in `test.c` follows QEMU.
The test does not program the LASI chip. The PC's ports have a
[minikernel group](../../../host/minikernel/groups/parport/README.md).
