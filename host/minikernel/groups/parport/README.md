# parport

QEMU's `isa-parallel` through
[`udi_parport`](../../../../drivers/udi_parport/PROVENANCE.md), on x86-64. Each
port writes what the printer gets to a file. The launcher compares the files
with the patterns that the guest should have printed.

`make check-parport` boots twice. The first boot has ports at 0x378 (IRQ 7),
0x278 (IRQ 5) and 0x268, which is declared without an interrupt, and nine
checks:

* The three ports are found and report a ready printer. QEMU's port at 0x3BC
  does not work, and the driver refuses it.
* 3161 bytes in pieces of 1 to 1980 raise an interrupt for each burst of 16.
* All three ports print at the same time, with two requests each.
* The port without an interrupt never enables it, also when it has to wait.
* Unknown operations and wrong sizes are refused.
* A write to a busy printer waits. The end of the busy state raises an
  interrupt, and the write goes on.
* With one write in progress and eight waiting the next is refused. A reset
  ends all nine and the printer works again.
* Unbind terminates three writes to a busy printer and leaves the port idle.
* The other ports still print, and unbind.

The printer is busy while the test holds the strobe line. That prints one
marked byte, which the expected files contain.

The `wrongirq` boot shows that the interrupt check can fail. QEMU's first port
uses IRQ 6, the declaration still says 7. The guest must report exactly one
failure. The text still arrives, by the driver's timer.
