# udi_xps_timer provenance

Original UDI-X code under BSD-3-Clause. Bind, unbind, the queue and the conversion of
times are those of this project's udi_mcf_timer.

The hardware facts are from the register header of Xilinx' bare-metal driver
(`xtmrctr_l.h`, MIT) and from the device tree binding of Linux. `hw/timer/xilinx_timer.c` of QEMU was read to learn what the model does. No code
was taken from any of them. Xilinx' product guide (PG079) could not be downloaded, so
nothing here has been compared with it.

## Supported

`xlnx,xps-timer-1.00.a`, the name that device trees also give the AXI Timer. The
platform provides:

- Register set 0, 32 bytes, or 16 for a core with one timer. 32-bit accesses.
  `plat_big_endian` if the bus is big-endian.
- `plat_clock_frequency`, the bus clock, 1 MHz to 1 GHz.
- Interrupt 0, active high until the driver clears its cause.
- `xps_timer_single` (boolean) if the core has one timer, `xlnx,one-timer-only` in a
  device tree. Without it the driver looks whether there is a second one.

Each timer runs once or again and again, and can be read. The operations are in
[timer_gio.h](../common/timer/timer_gio.h). Periods go from 10 us, our limit, to 2^32
clocks (69 s at 62 MHz). The core can be built with counters of 8 or 16 bits, which the
driver finds out, and which make the longest period shorter.

## Limitations

- The number of expiries counts interrupts. If one is held up for longer than a
  period, an expiry is lost.
- The driver relies on the environment to deliver an interrupt before the
  completion of a register access that came after it. UDI does not promise this
  order.
- Capture, the outputs, PWM and two timers in cascade are not used.
- SUSPEND does nothing. If the core loses its registers, START is needed.
- Binding stops both timers. Do not describe the core that the system itself uses.

## Tests

`make check-qtest GROUP=xilinx-soft`, QEMU 8.2.2, `petalogix-s3adsp1800`,
`petalogix-ml605` and `virtex-ml507`. Its
[README](../../tests/qtest/xilinx-soft/README.md) lists the checks and what the model
does differently.

Untested: real hardware, and a core with 8- or 16-bit counters.
