# i2c-eeprom

[`udi_at24`](../../../drivers/udi_at24/PROVENANCE.md) and
[`udi_i2cbus`](../../../drivers/udi_i2cbus/PROVENANCE.md), above `udi_mv64xxx_i2c`,
with QEMU's `at24c-eeprom` on `orangepi-pc`, `cubieboard` and `bpim2u`.

    make check-qtest GROUP=i2c-eeprom

* **All twelve sizes**, from 128 bytes to 256 KiB, up to four on a bus. The content
  is a file, or for models below 512 bytes, for which QEMU takes no file, written
  and read by an I2C master in the test. Reads and writes cross pages, and the
  borders between the I2C addresses of a chip. After each write all of the content
  is compared, from outside the driver. EEPROMs above 16 KiB are only read in part
  through the driver, near each multiple of 16 KiB. Twelve requests at once to each
  are served or refused.
* **Pages**: the bytes on the bus, from QEMU's trace, are those that a chip needs,
  page by page, each with its address and read back.
* **Errors**: a write protected EEPROM, one that is `read_only`, offsets behind the
  end, one that is absent, one with half of its addresses missing, one at an
  impossible address, one that refuses a byte each time, which is an I/O expander,
  lost arbitrations that end after 6 ms or never, and a bus error.
* **The bus driver** with three devices, two of which the test drives itself: a
  temperature sensor that is set through QEMU's monitor and an I/O expander. None
  can use the address of another. Devices without a proper address are left out.
  All have requests waiting at once. A bus of which nothing is described is not
  bound.
* **Unbinding** each of the three drivers with six requests outstanding, while the
  bus is stuck and while the EEPROMs do not answer, and binding them again.

`make check-qtest-faults GROUP=i2c-eeprom` changes a bit in the content or in what is
written, expects other pages, removes the write protection and withholds the
interrupts. Each run must fail.

The model has no write cycle and no pages, and answers to one address with one or
two address bytes. A chip with several addresses is made of several models here.
