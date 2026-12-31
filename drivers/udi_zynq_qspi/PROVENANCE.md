# udi_zynq_qspi

A driver for the SPI and flash controllers of AMD's (Xilinx's) Zynq-7000, ZynqMP and
Versal.

| `compatible` | Controller | File |
|---|---|---|
| `xlnx,zynq-spi-r1p6`, `cdns,spi-r1p6` | SPI, by Cadence, in the Zynq-7000 and ZynqMP | `spips.c` |
| `xlnx,zynq-qspi-1.0` | Quad-SPI of the Zynq-7000 | `spips.c` |
| `xlnx,zynqmp-qspi-1.0` | Generic Quad-SPI of the ZynqMP, with its DMA engine | `gqspi.c` |
| `xlnx,versal-ospi-1.0` | Octal-SPI of the Versal, by Cadence, with two DMA engines | `ospi.c` |

The DMA engines are AMD's "CSU DMA". They lie among the registers of these controllers
and are not separate devices here.

## Sources

The code is original. The hardware facts come from

* Linux 6.17's `drivers/spi/spi-cadence.c`, `spi-zynq-qspi.c`, `spi-zynqmp-gqspi.c` and
  `spi-cadence-quadspi.c`, and its device trees: registers, sequences, addresses,
* QEMU 9.2's `hw/ssi/xilinx_spips.c`, `hw/ssi/xlnx-versal-ospi.c`,
  `hw/dma/xlnx_csu_dma.c`, `hw/block/m25p80.c`, `hw/misc/xlnx-versal-pmc-iou-slcr.c` and
  `hw/arm/x*`, for registers that Linux does not use and for what the models do. The
  tests ran on QEMU 8.2.2.

Facts only. No Linux or QEMU code was copied. AMD's manuals (UG585, UG1085, AM011) were
not at hand, so check them before use on hardware.

## Interface

One `udi_gio` child per chip select, with the drafts (version 0.9) in
[`../common/spi`](../common/spi):

* `spi_gio.h`: limits, settings and holds, and on the SPI and the Zynq-7000's Quad-SPI
  controller transfers in both directions at once,
* `spi_flash_gio.h`: `SPI_GIO_OP_SEND`, `RECEIVE` and `READ_FLASH`, on all but the SPI
  controller,
* `spi_command_gio.h`, new with this driver: what differs on a controller that makes
  whole commands only. This is the Versal's.

The parent is the platform bus: register set 0 is the registers with those of the DMA
engines, interrupt 0 is required, `plat_clock_frequency` is the reference clock.
`spi_num_cs`, `spi_cs<N>_compatible` and `spi_cs<N>_max_hz` are as in `spi_gio.h`.
Register set 1 of `xlnx,versal-ospi-1.0` is the window onto the flash memory. The DMA
engine takes its address, `plat_reg1_base`. Register set 1 of `xlnx,zynq-qspi-1.0` is the
same, at 0xFC000000, but the device tree binding has no such set and Linux's device trees
do not give it. Without it the driver works and does not offer `READ_FLASH`. A board
description may add it for faster reads.

On the ZynqMP, chip selects 0 and 1 are the two on the lower data bus, 2 and 3 those on
the upper.

Open questions:

* The Versal has a multiplexer that gives the window either to the DMA engine or to
  processors, bit 1 of `OSPI_QSPI_IOU_AXI_MUX_SEL` in the PMC's `IOU_SLCR`. Linux asks
  the firmware to set it. This driver switches it if the register is register set 2 of
  the node, which no device tree has. Otherwise it stays as it is, and on
  hardware either flash reads by DMA or long writes would then fail.
* Whether SPI, or flash chips behind such a controller, deserve a metalanguage.

## Behaviour

* SPI and Zynq-7000 Quad-SPI: one fill of the FIFO at a time, 128 and 252 bytes, with an
  interrupt when all has come back. The last 1 to 3 bytes of a Quad-SPI transfer go
  separately. `READ_FLASH` uses the window, for the commands 0x03 and 0x0B with 3
  address bytes. Others are not supported.
* ZynqMP: 252 bytes at a time out, 16 KiB at a time in by DMA, the last 1 to 3 without.
* Versal: bytes under a hold are collected, up to 261. The end of the hold makes one
  command of them. Up to 13 bytes, or 5 and an answer of up to 256, go through registers. A
  longer one must have the form of a page program: a command byte, 3 or 4 address
  bytes, and data that ends within its page of 256 bytes. The driver tries the number
  of address bytes that is usual for the command first. Everything else is refused with
  `UDI_STAT_NOT_SUPPORTED`.
* `READ_FLASH` of the Versal uses DMA, 16 KiB at a time. If a transfer fails, the
  processor reads instead, and the driver does not use DMA again until the next bind.
* The fastest clocks are 50 MHz for the SPI controller, 40 MHz for the Quad-SPI
  controllers and 25 MHz for the Versal's. Above that they need delays which this driver
  does not set.
* An interrupt that gets lost is found by a timer. After six looks without an end, a
  transfer fails with `UDI_STAT_TIMEOUT`, and the controller is reset. A controller that
  reads as all ones gives `UDI_STAT_NOT_RESPONDING`.
* Unbind returns all requests with `UDI_STAT_TERMINATED`, waits for the end of a DMA
  transfer, makes the chip selects idle,
  switches the controller off and restores the registers that boot firmware may need.

## Tests

`make check-qtest GROUP=zynq-spi`, see its [README](../../tests/qtest/zynq-spi/README.md),
and `GROUP=zynq-spi-nor`, with `udi_spinor` on the chips.

## Limits

* Never run on hardware.
* **The Versal's DMA has not been seen to deliver data.** In QEMU 8.2 the engine cannot
  read the window: a check against re-entrance stops it. The tests see it fail and the
  processor take over. One test plays the engine, to check what the driver does. The DMA
  engine of the ZynqMP, which is of the same kind, works.
* No way to stop a DMA engine is known to us. When a client leaves, the driver lets the
  transfer end first. After a transfer that never ends, the engine may still hold its
  address and count, and only a reset of the whole block, which the driver has no access
  to, would clear them.
* One data line only.
* One chip select on the Zynq-7000's Quad-SPI. A second chip shares its pin with the first and is
  chosen by a bit that QEMU has in another register than Linux, so it could not be tested.
* Four chip selects on the SPI controller. More, with an external decoder, are not
  supported.
* The models ignore clocks and modes. Only the register values are checked.
* To program with 4 address bytes, use the commands that always have 4, such as 0x12. With
  0x02 the Versal's driver may take the wrong number. The bytes on the bus are
  the same, but QEMU writes them 4 at a time and then to wrong addresses.
* A client that keeps a chip select held stops all others. There is no time limit.
