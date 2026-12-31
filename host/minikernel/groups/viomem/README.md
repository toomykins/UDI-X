# viomem

QEMU's `virtio-mem-pci` through
[`udi_viomem`](../../../../drivers/udi_viomem/PROVENANCE.md), on x86-64 and
AArch64. The RISC-V build of QEMU 8.2.2 does not have the device. `test.c`
plays the OS that chooses the blocks and uses them. `drive.py` plays the host.
It sets the size with `qom-set requested-size`.

`drive.py` does not rely on what the guest says. It compares

* the address, block size, range, node and plugged size with
  `query-memory-devices`,
* each request with QEMU's trace,
* whole blocks with the guest's RAM as QEMU sees it.

`make check-viomem` boots five times. The plain boot, on `q35` for x86-64, has
nine checks:

* The driver reports the range, and nothing is plugged.
* A size of 32 blocks arrives as an event, with an interrupt.
* Three requests plug 11 blocks. The guest writes to both ends of each, and
  the host finds that and nothing else in the blocks. Queries report plugged,
  unplugged and mixed ranges.
* The device refuses blocks that are plugged already, not plugged or not
  usable, and more than the host asked for. The driver refuses bad lengths,
  offsets and block numbers. Nothing has changed afterwards.
* Three blocks are unplugged. Their contents are gone. The others are intact.
* While QEMU migrates, the device answers every change with `UDI_STAT_BUSY`.
  The migration goes to a socket that nobody reads, so it cannot end before
  the test cancels it. After that a request succeeds.
* With INTx disabled a request completes by the driver's timer. Eight more
  wait meanwhile and the next one gets `UDI_STAT_BUSY`.
* The host asks for four blocks while ten are plugged. The guest cannot plug
  more. It unplugs all, and the usable part shrinks.
* The driver unbinds while the device has one request and two more wait. All
  three are terminated, and the two blocks in use are intact. The heap shrinks
  by at least the size of the driver's DMA pages. Only `rebind` finds any leak.

| Boot | What |
|---|---|
| `nodes` | Two devices on two NUMA nodes with `dynamic-memslots=on`. QEMU then has the memory of a device in the address space only while a block of it is plugged, and `drive.py` checks that from outside |
| `rebind` | The driver is unloaded and loaded twice while four blocks are plugged, each time with one request in the device and one waiting. The blocks are intact, no memory is lost, and the new driver can unplug them. The client alone is also replaced twice, with requests under way |
| `odd` | Devices that QEMU does not have. The memory of an `ivshmem-plain` device stands in for the registers, and the test writes the configuration and the answers |
| `dead` | Bus mastering is switched off, so the device never answers. The driver gives up after 30 seconds, refuses more requests and unbinds. On x86-64 also `unplugged-inaccessible=off` |

The `odd` boot refuses nine impossible configurations without losing memory. A
device with blocks of 8 GiB then shows the 64-bit arithmetic, impossible
answers, an answer after the timeout and a broken queue. It has no interrupts.

`odd` and `dead` run in virtual time (`-icount`), so 30 seconds pass quickly.
`drive.py` has no part in them.
