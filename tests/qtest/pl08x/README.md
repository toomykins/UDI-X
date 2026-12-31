# pl08x

[`udi_pl08x`](../../../drivers/udi_pl08x/PROVENANCE.md) on QEMU's `pl080` (`versatilepb`) and `pl081`
(`realview-pb-a8`, `mps2-an505`). The window of memory is a part of the board's RAM. The test looks
at it itself, with 4 KiB on both sides, and compares every byte with its own copy.

    make check-qtest GROUP=pl08x

| Case | Checks |
|---|---|
| `versatilepb`, `realview-pb-a8` | Reads and writes of 1 to 60000 bytes. Copies of 1 to 1000 bytes for all 16 alignments of source and destination. Copies of 600000 bytes in words, 100000 in bytes and 200002 in halfwords, with one interrupt for each part. The width of the accesses and the bus master, in the registers. After unbind the controller is off |
| `mps2-an505` | The board's four controllers at the same time, then each with the data checks above |
| `parallel-pl080`, `parallel-pl081` | Twelve requests while interrupts are kept back: the first 8, or 2, have a channel each, the others have not started, and on the PL081 the last 2 find the queue full. Then the rest end well |
| `errors-pl080`, `errors-pl081` | Thirteen wrong requests. A bus error, a channel that goes off early, one that neither ends nor stops, alone and while others work, registers that are gone. A real reset of the controller with a request on its way. Lost interrupts, a late one whose reason the registers no longer show, and one of another device. An unbind that waits for a slow channel. A controller in use |
| `unbind` | Six unbinds in the middle of a copy, after 0 to 5 of its 10 parts |
| `masters`, `one-master` | Bus master 2 and no chains, if the board asks for it. A PL081 ignores that |
| `probe` | Six wrong descriptions are refused: another PrimeCell, too few registers, no interrupt, and no window or one beyond 4 GiB |

`make check-qtest-faults GROUP=pl08x` changes a bit of what the controller wrote, and withholds the
interrupts. Each run must fail.

What the test does for the board: on `mps2-an505` it lets the normal world use the controllers, as
secure firmware would. There the interrupt of the first controller comes from its output line, and
those of the others from their status registers, because QEMU reports the lines of one device only.

What the model lacks:

* A transfer is complete with the write that starts it. So no channel is ever seen at work, and
  requests are parallel only in that several are in the registers at the same time.
* There are no errors on the bus. Those of the `errors` cases, and channels that do not end or stop,
  are false values for the driver's reads.
* Both bus masters reach everything, and burst sizes are ignored. The test sees what the
  driver asks for, in the registers.
