# cfi-flash

The two banks of parallel flash of the RV64 and AArch64 `virt` boards, two x16
chips side by side with Intel commands (`cfi.pflash01`), through
[`udi_cfiflash`](../../../../drivers/udi_cfiflash/PROVENANCE.md) on the platform
bus. They have 32 MiB each on RV64 and 64 MiB on AArch64.

`make check-cfi-flash-rv64` and `-arm64` boot twice. The plain boot checks:

* The driver finds both banks in the one device tree node.
* 1036 blocks of the image in the second bank hold their pattern. Requests past the end
  are refused.
* Writes to erased flash, over data, across erase blocks and to the last block,
  zeroes, and a discard that covers one erase block and a sector on each side. The guest
  reads all but the last back. The launcher compares the whole image with
  one that it made itself.
* 350 KiB written to the first bank. `drive.py` reads them from the
  board's memory. This bank has no image: with one, the board would start from
  it instead of the kernel.
* After unbind the flash is readable as memory.

In the `readonly` boot the image is read-only. Writes and the discard fail, and
guest and launcher find it unchanged.

With one byte changed in the expected image, or in the image the guest reads,
the test fails.

The group brings its own build of the block client. The ordinary one refuses
to write to anything but the RAM disk.

QEMU's model erases and programs at once, so no request can be outstanding at unbind.
The [qtest test](../../../../tests/qtest/cfi-flash/README.md) covers that, other
boards and the AMD commands. The device has no interrupt.
