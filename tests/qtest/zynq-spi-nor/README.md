# zynq-spi-nor

[`udi_spinor`](../../../drivers/udi_spinor/PROVENANCE.md) on the flash chips behind
[`udi_zynq_qspi`](../../../drivers/udi_zynq_qspi/PROVENANCE.md), as disks. This shows
that the two drivers, written against the same headers and not against each other, work
together, also on the Versal, whose controller makes whole commands only.

    make check-qtest GROUP=zynq-spi-nor

| Case | Chips |
|---|---|
| `zynq-spi0` | 2 of 16 MiB on an SPI controller of the Zynq-7000 |
| `zynq-qspi` | 1 of 16 MiB on its Quad-SPI controller |
| `zynq-qspi-dt` | The same without its window, as device trees describe it |
| `zcu102-spi0` | 1 of 1 MiB on an SPI controller of the ZynqMP |
| `zcu102-gqspi` | 4 of 64 MiB on its Quad-SPI controller |
| `versal-ospi` | 4 of 128 MiB on the Octal-SPI controller of the Versal |

On each chip the test reads up to 64 KiB (`zynq-spi0`: 16 KiB), rewrites 512 bytes in the middle of an erase
unit and 5 KiB across a boundary, and compares every byte of the image. After an unbind
in the middle of a read everything binds and reads again.

`make check-qtest-faults GROUP=zynq-spi-nor` changes a bit of an image. The run must
fail.

Protection, errors and other chips are in [`spi-nor`](../spi-nor/README.md), and the
controllers' details in [`zynq-spi`](../zynq-spi/README.md).
