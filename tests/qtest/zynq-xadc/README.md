# zynq-xadc

[`udi_zynq_xadc`](../../../drivers/udi_zynq_xadc/PROVENANCE.md) on QEMU's `xlnx-zynq-xadc`, on
`xilinx-zynq-a9` with qemu-system-arm and, in `values-aarch64`, qemu-system-aarch64.

    make check-qtest GROUP=zynq-xadc

QEMU's converter measures nothing. Its 128 registers keep what is written to them. The test writes
them itself, past the driver, and works out what they mean.

* `values`: 28 measurements of a temperature and six voltages are exact, with one interrupt each
  and no waiting. Fault and range flags. Unbind puts the link's settings back.
* `limits`: all 13 come from the right registers and are set to the nearest step. The other
  registers do not change. The ends of the ranges.
* `errors`: 14 bad requests. Old words in the FIFO, up to a full one. No interrupt. Answers that
  are late or never come, a FIFO that is never empty, a link that is gone or was reset, a limit
  that reads back wrong. The next request works each time. Unbind with four requests.
* `choice`: six clocks, no clock, no interrupt, and four wrong devices.
* `shared`: another device on the interrupt line.

Registers are replaced on their way to the driver for the errors that the model cannot make.

`make check-qtest-faults GROUP=zynq-xadc` changes one measurement by one step, changes a limit
behind the driver's back, and withholds the interrupts. Each run must fail.
