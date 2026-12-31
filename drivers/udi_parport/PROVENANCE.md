# udi_parport

A driver for the PC parallel port with a printer. It writes in the
compatibility mode of IEEE 1284 ("Centronics") with the data, status and
control registers that every such port has.

## Sources

The code is original. These supplied facts, and no code was copied from them:

* IEEE 1284 compatibility mode, as generally described: the order of data,
  nStrobe, Busy and nAck, 750 ns for each phase of the strobe and 50 us for
  nInit. The standard itself was not at hand. The driver waits 1 us for a
  phase.
* Linux 6.17 `include/uapi/linux/parport.h`: the bits of the status and
  control registers. `drivers/parport/parport_pc.c`: the usual addresses, and
  that the data register reads back what was written. `parport_gsc.c`: the
  port of HP's LASI chip has the same registers, 0x800 into its block.
* QEMU 9.2 `hw/char/parallel.c`, `hw/hppa/machine.c`: what the models do.

## Interface

[`parport_gio.h`](parport_gio.h) defines a `udi_gio` provider, version 0.9:
the standard `WRITE`, and custom operations for the status and a printer
reset. A custom one is answered while a write hangs, so that a client can ask
for the reason.

Open questions:

* UDI 1.01 leaves custom `udi_gio` operations to each pair of drivers. A
  printer, or a parallel port that other device drivers can share, may deserve
  a metalanguage. That is a decision for the interface's owner.
* `UDI_GIO_OP_WRITE` has no way to report a partial write. The client has to
  ask `STATUS` for the byte count after an error.
* `hp,lasi-lpt` is a name of this tree. PA-RISC firmware identifies the port
  by a hardware version number (0x74), for which no bus attribute exists here.
* The PC's port has no PCI function. The host presents it with vendor 0x5043
  and device 0x0400, as the
  [drop-in groups](../../host/minikernel/groups/README.md) describe.

## Behaviour

* Up to 16 bytes go out in one burst, 50 to 200 us long. The interrupt of the
  last byte's nAck starts the next one.
* The status register of a standard port does not tell whether it raised an
  interrupt. The driver enables the port's interrupt only for the last byte of
  a burst or while it waits, and the handler claims it only then and disables
  it again. Another device's interrupt on the same line is thus claimed by
  mistake once for each wait at most.
* A 100 ms timer finds lost interrupts. After four in a row, or if the port
  has none, a 1 ms timer drives it.
* A write ends when the printer has taken the last byte. It fails after one
  second without progress if the printer is out of paper, off line or reports
  a fault, and after 30 seconds if it is only busy. The writes behind it fail
  too.
* The bind writes to the data lines but gives no strobe and does not reset the
  printer. It fails if the data register does not read back.

## Tests

QEMU 8.2.2:

* `make check-parport`: `isa-parallel` at 0x378, 0x278 and 0x268 on x86-64.
  See the [group](../../host/minikernel/groups/parport/README.md).
* `make check-qtest GROUP=parport`: the port of the HP B160L, with injected
  printer errors. See the [test](../../tests/qtest/parport/README.md).

## Limits

* QEMU's `isa-parallel` at 0x3BC, its third default address, does not work.
  The model takes the three low bits of the port number for the register, so
  0x3BC is register 4. The driver refuses it as it would an empty address. A
  real port there should work and is untested.
* No real hardware was used.
* No input: neither nibble, byte, EPP nor ECP mode, and no device ID. QEMU
  emulates them only with a host's parallel port behind the model.
* ECP ports (PNP0401) are not matched. They need their mode register set.
* A printer that is busy for more than 30 seconds fails the write. This time
  is fixed.
* Untested: a second `STATUS` or `RESET` while one runs, which gets
  `UDI_STAT_BUSY`. In both test hosts the first has ended before the second
  arrives. Failed register accesses are untested too.
