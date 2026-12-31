# udi_zynq_xadc

The analog-to-digital converter (XADC) of the Xilinx Zynq-7000 (`xlnx,zynq-xadc-1.00.a`), as the
sensor of the chip's temperature and supply voltages.

## Sources

The code is original. The hardware facts come from

* Linux 6.17's `drivers/iio/adc/xilinx-xadc-core.c` and `xilinx-xadc.h`, for the link between the
  converter and the processors, the converter's registers and what their values mean, and
  `zynq-7000.dtsi` for the name, address, interrupt and clock,
* QEMU's `hw/adc/zynq-xadc.c`, for the depth of the FIFOs and what the model does.

No Linux or QEMU code was copied.

Xilinx's manuals, UG480 for the converter and UG585 for the link, were not at hand. Compare the
driver with them before it is used on hardware.

## What the platform has to provide

* Register set 0, at least 0x1c bytes, 32-bit accesses.
* If possible interrupt 0. Without it the driver looks for an answer every millisecond.
* If possible `plat_clock_frequency`, the link's clock, which `udi_zynq_slcr` reports as clock 12
  on a Zynq-7000. The driver divides it by 2, 4, 8 or 16 to at most 50 MHz, and by 16 if the
  rate is not known.

## Interface

A `udi_gio` child with the operations of
[`../common/hwmon/hwmon_gio.h`](../common/hwmon/hwmon_gio.h), a draft of version 0.9.
[`../common/platform/plat_dev.c`](../common/platform/plat_dev.h) and
`../common/gio/gio_children.c` do what has nothing to do with the converter.

| channel | what |
| --- | --- |
| 0 | temperature, with an upper limit |
| 1, 2, 3 | VCCINT, VCCAUX and VCCBRAM of the programmable logic, with both limits |
| 4, 5, 6 | VCCPINT, VCCPAUX and VCCO_DDR of the processors, with both limits |

Open question: the draft has no names for channels, so a client has to know this table.

## Behaviour

* A value has 12 bits: 0.123 degrees or 0.73 mV a step.
* Each command to the converter brings back the result of the one before. A request is three
  commands, and the third word is the answer. SET_LIMIT writes, reads back and compares.
* The interrupt says that three words are there. It is on only during a request.
* After 10 ms without an answer the request fails, and the link is reset for the next one.
* 0 K, which a converter that has measured nothing shows, is `HWMON_FAULT`. The highest step is
  `HWMON_RANGE`.
* Bind resets the link. Unbind stops it and puts back the settings that bind found. Limits
  stay as they were set.

## Tests

`make check-qtest GROUP=zynq-xadc` with QEMU 8.2.2's `xilinx-zynq-a9`. See the
[test](../../tests/qtest/zynq-xadc/README.md).

## Limits

* Never run on hardware. QEMU's converter measures nothing, so that the real one converts all
  seven by itself after its own reset is not tested. The driver does not set its sequencer.
* The limits are the converter's alarm thresholds. Its alarms are not used, as the draft has no
  events for them. Nor is the shutdown at too high a temperature changed.
* Not offered: the external inputs, the lowest and highest values since reset, and calibration.
* Not tested: a second client, which is refused, and a platform bus that refuses the bind or the
  interrupt.
* The same converter behind a bus of the programmable logic (`xlnx,axi-xadc-1.00.a`) is another
  device.
