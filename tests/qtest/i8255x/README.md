# i8255x

[`udi_i8255x`](../../../drivers/udi_i8255x/PROVENANCE.md) where its
[minikernel group](../../../host/minikernel/groups/i8255x/README.md) cannot take it.
The test is at the other end of the wire and uses the common NIC checks in
[`checks/nic.h`](../../../host/qtest/checks/nic.h).

    make check-qtest GROUP=i8255x

| Case | Machine | Device | |
|---|---|---|---|
| `pc` | `pc` | `i82559c` | The common checks: all frame sizes, filter, bursts, a flood, unbind with frames waiting |
| `sun4u` | `sun4u`, big-endian | `i82551` | The same |
| `g3beige` | `g3beige`, big-endian | `i82557b` | The same |
| `busy` | `pc` | `i82801` | The command register seems busy for one read when the receiver starts, and for 500 before a frame is sent. No frame is lost |
| `hang` | `pc` | `i82558b` | Unbind while the chip cannot fetch its list and 12 frames wait. None is sent and all are freed |
| `refused` | `pc` | `i82559er` | No chip, no EEPROM, a bad checksum and no PHY |
| `group-address` | `pc` | `i82550` | A group address in the EEPROM |

`busy` and `refused` change what the driver reads from registers. QEMU's model never
does this by itself. The driver has to refuse the card in the last two cases, while an
`i82562` in the next slot binds. The host then finds no control block, channel or
memory left, as after every run.

`make check-qtest-faults GROUP=i8255x` changes a bit on the wire in each direction,
withholds the interrupts, keeps the command register busy for longer than the driver
waits, lets the hanging chip work, and leaves out the misread registers. Each run must fail.

Not covered: a bridge that refuses the bind or the interrupt, and failed allocations.
