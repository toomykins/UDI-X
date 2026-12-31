# udi_cfiflash

A driver for parallel NOR flash that answers the Common Flash Interface (CFI)
query, with the Intel (0001 and 0003) or AMD (0002) command set. It binds to
device tree nodes with `cfi-flash` on the platform bus.

## Sources

The code is original. Its frame, from bind to unbind, follows
`udi_mv64xxx_i2c`, by the same authors. The hardware facts come from

* Linux 6.17's `drivers/mtd/chips` and device tree binding `mtd-physmap`: the
  query table, commands, status bits, the ways chips are wired, and the reversed
  region list of top boot chips,
* QEMU 9.2's `hw/block/pflash_cfi01.c`, `pflash_cfi02.c` and the boards that use
  them, for what the models do.

JEDEC's JESD68 (CFI) and the datasheets of chips define all this, but were not at
hand and were not checked. No Linux or QEMU code was copied.

## Interface

A `udi_x_blk` (draft 0.91) provider. Each register set of the node with flash
in it becomes one disk of 512-byte blocks.

* A write that only clears bits is programmed in place. For any other the erase
  block is read into memory, erased and programmed again. **If power fails in
  that time, or programming fails, the block is lost**, also the parts that the
  request did not name. There is no wear levelling. This suits firmware images
  and settings, not a busy file system.
* All data programmed is read back and compared before the request ends. There
  is no cache, so FLUSH has nothing to do and FUA is free.
* DISCARD erases the erase blocks that lie in the range as a whole, unless they are
  blank, and leaves the rest alone. WRITE_ZEROES programs zeroes, which never
  needs an erase.
* `opt_transfer`, `discard_gran` and `phys_shift` give the largest erase block.
* Unbind finishes the erase block being changed. Then the request ends with
  `UDI_STAT_TERMINATED` and `done` tells how far it came.
* Chips that report a lock or a missing programming voltage give
  `UDI_X_BLK_STAT_READ_ONLY`, other errors `UDI_X_BLK_STAT_MEDIUM`. The status
  bits are in `detail`. Busy chips are given up after the maximum in the
  CFI table, but within 5 to 30 s for an erase and 0.1 to 2 s for programming.
  Requests then fail with `UDI_STAT_TIMEOUT` until the chips are ready again.

Open question: whether flash deserves a metalanguage of its own, with erase blocks,
locks and one-time programmable areas, and a translation layer above it.

## How the chips are found

The platform bus does not pass on the `bank-width` property. The driver tries a
bus of 4, 2 and 1 bytes, and chips with one, two or four bus words to a word of
their own. The answer tells how many chips share the bus and at which end
their low byte is. This allows for one, two or four chips side by side, x8, x16 or x32,
in little- and big-endian wiring. The probe writes F0h and FFh to offset 0 and
98h to the query address. Nodes should name real flash only.

Nothing in the table is trusted: erase blocks must be powers of 2 from 512 bytes to
512 KiB (all chips together), at most four regions, and the sum must be the
size of the chips or of the register set. Only the first chips are used if the
register set is larger.

## QEMU

Tested with QEMU 8.2.2:

* `cfi.pflash01`: `make check-group-rv64` and `-arm64` with `GROUP=cfi-flash`,
  both banks of the `virt` boards. See the
  [test](../../host/minikernel/groups/cfi-flash/README.md).
* `cfi.pflash01` and `cfi.pflash02` on ten other boards:
  `make check-qtest GROUP=cfi-flash`. See the
  [test](../../tests/qtest/cfi-flash/README.md).

What the models do differently:

* On `sh4eb`'s `r2d`, a big-endian board, `cfi.pflash02` is set to little-endian.
  It programs data that way, and reads it so in the first 42 reads after a
  command, but later as big-endian. So data written comes back with the bytes
  of each word swapped. The driver finds the flash, sees the wrong data and
  reports writes as failed. That board does not work.
* On the little-endian `malta` the board code swaps the bytes of the first
  3.9 MiB in memory when it starts, but not in the image. The test uses the
  big-endian one.
* `cfi.pflash01` erases and programs at once. `cfi.pflash02` programs at once,
  and takes 0.6 ms of virtual time for an erase.
* Neither model says that its image is read-only before a write.

## Limits

* Never run on hardware.
* The models never fail or take long on Intel commands and never set DQ5. The
  qtest test replaces what the driver reads to get there. That shows the driver's
  part only, and for AMD chips only an erase that gives up.
* Not tested, as no model has them: AMD chips that take long to program a word,
  top boot chips with a reversed region list, chips in byte mode, four chips side
  by side, and an Intel chip whose write buffer is not free at once.
* Not tested: more than one request in the queue, as the test client sends the next
  one only after the answer, and an access to the registers that fails.
* The AMD write buffer and unlock bypass are not used. Programming goes word by
  word, which is slow on large chips.
* Intel chips that lock all blocks at power-up are not unlocked. Writes to them
  fail with `UDI_X_BLK_STAT_READ_ONLY`.
* Suspend and resume are acknowledged and nothing else.
* The partition component may bind to the disks and look for a table there.
