# ivshmem

QEMU's `ivshmem-plain` and `ivshmem-doorbell` through
[`udi_ivshmem`](../../../../drivers/udi_ivshmem/PROVENANCE.md), on x86-64,
RV64 and AArch64. The plain device shares a 16 MiB file. For the doorbell
device `drive.py` is the ivshmem server, which QEMU does not install, and
also the other peer. It speaks the protocol of QEMU's `ivshmem-spec.rst`
over a Unix socket.

`make check-ivshmem` boots four times. The first boot has twelve checks:

* Sizes, the ID that the server gave out, and the number of vectors.
* The BARs are as before the driver measured them.
* The guest reads what the host wrote at both ends of the file.
* Writes of 1 to 40002 bytes at all alignments. The host compares all 16 MiB
  of the file, so stray bytes would show.
* The same in both directions for the server's memory.
* Bad ranges, lengths and operations are refused.
* Each ring of the guest reaches the right one of the host's eventfds, once.
  Rings for peers that do not exist reach none.
* Each ring of the host becomes one event with the right vector.
* 50 times the guest writes a number and rings, and the host answers with its
  square and rings back. The heap does not grow meanwhile.
* A peer leaves and another one comes: the new one hears rings, the old one
  no longer does.
* Nine requests are accepted and the tenth gets `UDI_STAT_BUSY`.
* Unbind of both devices, each with one long write running and eight waiting,
  returns the requests and switches MSI-X off. A ring after that leaves the driver's old page alone.

The other boots:

| Variant | Difference |
|---|---|
| `corrupt` | The host changes one bit of the file. The guest must report exactly that byte |
| `fewer` | The server connects two of the device's four vectors. The driver must find out |
| `many` | 300 vectors, of which the driver uses 256, and `ioeventfd=off` |

The device has MSI-X only and the guests have no such interrupts. The driver
lets the messages go to memory and polls, see its PROVENANCE.md. So this
group shows that the messages arrive, but no processor interrupt.
