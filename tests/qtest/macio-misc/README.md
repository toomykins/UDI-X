# macio-misc

[`udi_macio_misc`](../../../drivers/udi_macio_misc/PROVENANCE.md) on QEMU's `macio-gpio` and
`macio-nvram`.

    make check-qtest GROUP=macio-misc

* `gpio`, on `mac99,via=pmu`: every pin but the PMU's becomes an output, high and low.
  After each of 500 random writes and changes of direction all 35 registers, read past the
  driver, are as the test's own record says, with the bits kept that the driver does not
  know. An output gets its level and direction in one write, and pins that go low are written before
  those that go high. Wrong requests change nothing. Unbinding and binding change no pin.
* `pmu`: an input that another device moves. The PMU pulls pin 1 low when its clock ticks
  after a second.
* `gpio-refused`: registers of all ones, and a node without all pins.
* `gpio-inflight`: an unbind overtakes eight requests. Each is done or left no trace.
* `nvram-g3beige`: 16 registers from byte to byte. The driver reads the two partitions that QEMU
  makes, with the right checksum. All of the memory and nine pieces are written, and each time the
  image file behind it is compared. Wrong requests change nothing. A byte that reads back
  wrong is an error. An unbind in a long write stops it after a part.
* `nvram-mac99`, `nvram-mac99-u3`: the same with 2 registers from byte to byte, with a 32-bit and a
  64-bit CPU. QEMU has no image file for these, so the test compares the memory past the
  driver.
* `nvram-refused`: nodes with an odd size and one of a flash chip are left alone.

`make check-qtest-faults GROUP=macio-misc` changes a pin, takes another pin for the PMU's, and changes a
bit of the image or the memory. Each run must fail.

What the setup and the model do:

* The mac-io chip is a PCI device. The test gives it its address, as the firmware
  would.
* The model of the GPIO cell exists only with `via=pmu`. It has no output lines, so the test
  sees the pins only in the registers.
