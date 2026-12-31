# udi_sifive_otp provenance

Original code for this port (BSD-3-Clause): the one-time programmable memory of SiFive's
FU540, which holds the board's serial number. A `udi_gio` provider that reads. The
skeleton comes from this project's `drivers/udi_sifive_gpio`.

## Sources

- SiFive, "FU540-C000 Manual" v1.0, chapter 18.
- U-Boot's `drivers/misc/sifive-otp.c`, for two facts: a word is valid 40 us after the
  clock rises, and the clock stays low for 10 us. The manual refers to the memory's data
  sheet for these, which is not public. No code was taken from U-Boot.
- QEMU's `hw/misc/sifive_u_otp.c`, read for what the model leaves out. No code was taken
  from it.

## What the platform has to provide

- Register set 0, at least 0x3C bytes, 32-bit accesses.

## Interface

- The child has the attribute `gio_type` "otp". `bind_ack` reports 16384 bytes.
- `UDI_GIO_OP_READ` with `udi_gio_rw_params_t`: offset and size are multiples of 4, and
  the words are little-endian. The first 1 KiB is SiFive's. Word 0xFC is the serial
  number, with its complement in the next.
- The answer is `udi_gio_xfer_ack`, or `udi_gio_xfer_nak` with `UDI_STAT_NOT_UNDERSTOOD`
  (offset or size), `UDI_STAT_NOT_SUPPORTED` (another operation), `UDI_STAT_HW_PROBLEM` (a
  register does not keep its value) or `UDI_STAT_TERMINATED` (unbound).

## Limits

- The driver cannot program the memory. A wrong bit there can never be undone, and
  nothing in this project needs it.
- A word takes 50 us, in which the CPU waits. The whole memory takes 0.2 s.
- The memory has no checksum, so a cell that has gone bad is not noticed.

## Open questions

- Whether memories of this kind (OTP, fuses, NVRAM) should have a shared `gio_type`, or a
  metalanguage. Only the standard read operation is used here, so a client would hardly
  change.

## Public test

`make check-qtest GROUP=sifive` runs this driver on QEMU's `sifive_u`. See its
[README](../../tests/qtest/sifive/README.md). The end of a read in the middle, because
the client unbinds, is not tested: the test host does not get between two transactions.

The driver has not run on real hardware.
