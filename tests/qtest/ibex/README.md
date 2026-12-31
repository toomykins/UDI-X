# QEMU's opentitan and shakti_c

`make check-qtest GROUP=ibex` runs four drivers on QEMU's models of lowRISC's
OpenTitan (`qemu-system-riscv32 -M opentitan`) and IIT Madras' SHAKTI C class
(`qemu-system-riscv64 -M shakti_c`). The results in the PROVENANCE files are from
QEMU 8.2.2. No firmware runs, and nothing of either project is needed.

| Driver | QEMU device | Cases |
|---|---|---|
| `udi_opentitan_uart` | `ibex-uart` | `uart`, `uart-errors`, `uart-polled`, `uart-choice` |
| `udi_shakti_uart` | `shakti-uart` | `shakti`, `shakti-wired` |
| `udi_opentitan_timer` | `ibex-timer` | `timer`, `timer-1mhz`, `timer-errors`, `timer-wrap`, `timer-choice` |
| `udi_opentitan_spi` | `ibex-spi` | `spi` and those that begin with `spi-` |

- **UARTs.** The test is at the other end of the line and compares every byte, up
  to 4096 in one piece each way. It reads the registers of the line and compares
  them with values from floating point. It stops the transmitter, takes the
  device away, and unbinds with requests outstanding.
- **Timer.** The counter is the virtual time. The test reads it and the compare
  register, and looks one tick before and at each expiry. `timer-wrap` takes the
  counter past 32 bits.
- **SPI.** A flash chip (`m25p80`) is on the bus. The test reads its ID and its data,
  erases a sector, programs a page and compares the whole image.

## What the test adds to the models

Parts of the hardware are missing in the models. Where a driver depends on one, the
test stands in for it. These parts are checked against the test's reading of
the documents, not against QEMU:

- `ibex-spi` never drives its chip select. The test drives the chip's input
  from what the driver writes to COMMAND and CONTROL. Only `spi-both` does without,
  where the chip is always selected.
- `spi-hardware` and `spi-hardware-errors` change the registers on the way, so that
  segment lengths, STATUS and the events are those of OpenTitan's RTL. The data still
  goes through the model.
- `shakti-uart` has no interrupt and never says that its transmitter is empty.
  `shakti` runs on the model as it is, by polling. `shakti-wired` adds both.
- Neither UART model has a bad line. The errors are raised with INTR_TEST, which
  OpenTitan has for that, and by writing to SHAKTI's STATUS, which only the
  model allows.
- `ibex-uart` has no break on its output. The test looks at the register.

## What is not tested

Baud rates and SPI clocks on a wire, the modes of the SPI clock, and FIFOs as deep
as in hardware: QEMU's UART holds 16 bytes to send and 1 received. Nothing here has
run on real hardware.

`make check-qtest-faults GROUP=ibex` shows that the checks can fail: without
interrupts, with changed bits in each direction and in the image, and with wrong
clocks and periods.
