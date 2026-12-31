# udi_nrf51_rng provenance

Original code for this port (BSD-3-Clause): the random number generator of Nordic's nRF51
as a `udi_gio` provider that reads, like `drivers/udi_viorng`.

## Sources

- Nordic, "nRF51 Series Reference Manual" v3.0, chapter RNG: registers, and that the bias
  correction makes the values uniform and slower.
- Zephyr's `nrf51822.dtsi` and its binding `nordic,nrf-rng`: the name. No code was taken
  from Zephyr.
- QEMU's `hw/misc/nrf51_rng.c`, read for what the model leaves out. No code was taken
  from it.

## What the platform has to provide

- Register set 0, at least 0x50C bytes, 32-bit accesses, and interrupt 0. Without the
  interrupt the bind is refused.

## Interface

- The child has the attribute `gio_type` "entropy". `bind_ack` reports no size.
- `UDI_GIO_OP_READ` with an offset of 0 fills the whole `data_buf`, of any size.
- The answer is `udi_gio_xfer_ack`, or `udi_gio_xfer_nak` with `UDI_STAT_NOT_UNDERSTOOD`
  (an offset), `UDI_STAT_NOT_SUPPORTED` (another operation), `UDI_STAT_TIMEOUT` (no byte
  for 0.5 s), `UDI_STAT_NOT_RESPONDING` (the registers are gone), `UDI_STAT_HW_PROBLEM`
  (six equal bytes in a row), `UDI_STAT_BUSY` (eight requests wait) or
  `UDI_STAT_TERMINATED` (unbound).

## Behaviour

- The bias correction is on. A byte then takes 0.7 ms on average, and has an interrupt.
- The generator runs while there are requests and up to 20 ms longer. Bytes that arrive
  then are thrown away.
- Good values repeat a byte six times in a row with a chance of 2^-40. This catches a
  stuck source. It does not replace the health tests of an entropy pool.

## Public test

`make check-qtest GROUP=nrf51` runs this driver on QEMU's `microbit`. See its
[README](../../tests/qtest/nrf51/README.md).

The driver has not run on real hardware.
