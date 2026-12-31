# esp

[`udi_esp`](../../../drivers/udi_esp/PROVENANCE.md) on the boards that have an
NCR 53C9x of their own (`sysbus-esp`), with four disks, one of them at LUN 5,
and a CD. The PCI chip has a
[minikernel group](../../../host/minikernel/groups/esp/README.md).

    make check-qtest GROUP=esp

| Cases | Board | Manifest | What moves the data |
|---|---|---|---|
| `ss5`, `ss20`, `lx`, `ss600mp` | the Sun of that name | `sbus.txt` | `sparc32-espdma`, through the IOMMU |
| `magnum`, `pica61` | the MIPS Jazz machine | `jazz.txt` | channel 0 of the `rc4030`, through its page table |
| `q800` | Macintosh Quadra 800 | `mac.txt` | the CPU |

* These cases read every block in pieces of 512 bytes to 64 KiB and compare it
  with the image. They count the interrupts, read from two disks at once, and
  overwrite all of a disk but its last block. The test then compares the image.
  Unbinding with one command on the bus and one waiting ends both. The
  read-only images must not change.
* `ss5-errors`, `magnum-errors`, `q800-errors`: replies that are shorter or
  longer than the buffer, a bad address, command, CDB and block, a write to a
  protected disk and one with too little data. Injected: a parity error, a DMA
  error (not on `q800`), an interrupt that is lost for 20 seconds. Each time
  the driver resets the bus and goes on.
* `ss5-errors` also looks at the direction bit of the DMA engine during a read
  and a write, as the model ignores it, and injects DMA addresses as from a
  24-bit counter and with read-ahead.
* `q800-errors` also has a chip that makes a break in a read and in a write, one
  that leaves the data phase just before the driver looks again (the data port
  must not be used), and the odd last byte of a short reply in the FIFO.
* `ss5-refused`, `magnum-refused`, `q800-refused`: no chip, no interrupt and, on
  the Sun, an older DMA engine. The driver does not bind, and binds later.

`make check-qtest-faults GROUP=esp` changes a bit on a disk and one of what was
written, and drops the interrupts. Each run must fail.

`boards.h` writes the page tables, which is the work of a kernel. Bus addresses
differ from RAM addresses everywhere.

What the models do not do:

* DMA is complete at once. The FIFOs of the engines never have to drain, and
  their addresses are exact.
* On `q800`, a reply of odd length that is shorter than the buffer never ends.
  The test leaves these out of the length check, checks once that the timeout
  ends such a command, and twice plays the chip's part: it reads the last byte
  from the port, which makes the model interrupt, and injects it into the FIFO.
  A reply to a request of up to 16 bytes is padded to 16, which no check
  covers. An access to the data port at the wrong time is a bus error on the
  real machine. The model allows it.
* The interrupt is taken from the output of the DMA engine on the Suns, from the
  input of the `rc4030` on the Jazz machines and from the chip on `q800`. The
  interrupt controllers behind them have no part in the test.
