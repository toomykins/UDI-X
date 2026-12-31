# cfi-flash

[`udi_cfiflash`](../../../drivers/udi_cfiflash/PROVENANCE.md) against QEMU's two
models of CFI flash, as the boards wire them:

| Case | Board | Model | Bus | Flash |
|---|---|---|---|---|
| `versatilepb` | `versatilepb` | `cfi.pflash01` | 32 bits, one chip | 64 MiB |
| `vexpress` | `vexpress-a9` | `cfi.pflash01` | 32 bits, two x16 chips | two banks of 64 MiB |
| `ml605` | `petalogix-ml605` | `cfi.pflash01` | 16 bits | 32 MiB |
| `malta` | `malta`, big-endian | `cfi.pflash01` | 32 bits, big-endian | 4 MiB |
| `sam460ex` | `sam460ex` | `cfi.pflash01` | 8 bits | 1 MiB |
| `pc` | `pc` | `cfi.pflash01` | 8 bits | 1 MiB in blocks of 4 KiB |
| `zynq` | `xilinx-zynq-a9` | `cfi.pflash02` | 8 bits | 64 MiB |
| `r2d` | `r2d` | `cfi.pflash02` | 16 bits | 16 MiB |
| `musicpal` | `musicpal` | `cfi.pflash02` | 16 bits | 8 MiB, visible four times |
| `musicpal-boot` | `musicpal` | `cfi.pflash02` | 16 bits | the same with blocks of 16, 8, 8, 32 and 64 KiB |
| `canon` | `canon-a1100` | `cfi.pflash02` | 32 bits | 4 MiB, visible 32 times |

    make check-qtest GROUP=cfi-flash

Each of these cases checks:

* The size that the driver found. Reads equal the image. Requests past the end are
  refused.
* Writes to erased flash, over data, to the last block and, except on `zynq`,
  whose blocks take too long, and `pc`, across two erase blocks. Zeroes. A discard
  that covers one erase block and parts of its neighbours.
* Then the whole image, byte by byte: what was written is there and nothing else
  has changed. `canon-a1100` takes no image. QEMU's monitor writes its memory
  to a file.
* Unbind in the middle of a write (`cfi.pflash02`) or discard (`cfi.pflash01`)
  of three erase blocks. The request ends with an error, and each erase block
  is entirely old or new.

The second bank of `vexpress` gets fewer writes, and must not affect the first.
More cases:

| Case | |
|---|---|
| `intel-errors` | On `petalogix-ml605`, with injected answers: a program error, a locked block and an erase error are reported although the data is right. The driver waits for a slow erase and a slow word, and gives up an erase that never ends, and uses the flash again only when it is ready. All of the above without a write buffer. A table with nine regions or an unknown command set is refused, a wrong chip size is not |
| `amd-errors` | On `r2d`, with injected answers: an erase that the chip gives up (DQ5) is reported, and the flash is usable afterwards |
| `intel-ro`, `amd-ro` | A read-only image: writes and discards fail, and data and image stay as they were |
| `absent` | The first of two register sets has nothing behind it |

`make check-qtest-faults GROUP=cfi-flash` changes one bit in the flash or of
what was written. Each run must fail.

The driver uses no interrupt and no DMA. The boards have no such device tree
node in every case: the test describes them. What the models leave out is in
the driver's `PROVENANCE.md`. A run takes from 5 s to a minute, or more on a busy
machine, as every access is a message to QEMU.
