# udi_cmsdk_uart provenance

Original code for this port (BSD-3-Clause): the APB UART of Arm's Cortex-M System Design
Kit (CMSDK) as a `udi_x_serial` 0x091 provider. The queues, the engine and the
unbind come from this project's `drivers/udi_sifive_uart`. The registers, the PIO lists,
the two interrupts and the idle detection are new.

## Sources

- The manual, "Arm Cortex-M System Design Kit Technical Reference Manual", ARM DDI 0479,
  could not be downloaded. Nothing here has been compared with it.
- Arm's CMSIS header `ARMCM3.h` and its relatives, for the registers.
- Linux's binding for `arm,mps2-uart` and its `mps2.dtsi`, for the names, the order of the
  interrupts and the clock. Zephyr's binding and its `mps2_base.dtsi` and
  `mps3_common_soc_peripheral.dtsi`, for the name `arm,cmsdk-uart` and the order there.
- QEMU's `hw/char/cmsdk-apb-uart.c`, which follows the manual, for the interrupts, the ID
  registers, and that BAUDDIV has 20 bits and is at least 16. `hw/arm/mps2*.c` for how
  the boards are wired.

No code was taken from Linux, Zephyr or QEMU.

## What the platform has to provide

- Register set 0, 4 KiB, 32-bit accesses.
- `plat_clock_frequency`: the rate of PCLK. The driver does not follow a change of it.
- Interrupts. One is the combined one. If there are more, those of `arm,mps2-uart` are
  the receiver's and then the transmitter's, as in Linux's binding, and those of
  `arm,cmsdk-uart` the other way round, as in Zephyr's device trees. The others are not used.
  Without interrupts the driver polls every 20 ms, so it then takes one byte in that time.

## Behaviour

- The bind checks the ID registers (part 0x821) before it writes anything.
- Unbind stops the receiver and the interrupts, but not the transmitter: the last byte may
  still be on its way.
- An overrun is reported with the bytes that came in at about that time
  (`UDI_X_SERIAL_RX_ERR_IMPRECISE`).

## Limits

- 8 data bits, no parity, one stop bit, no modem lines, no break: the hardware has no
  others. XON/XOFF works.
- No FIFO. At high rates bytes are lost if the system is slow to answer an interrupt.
- FLUSH cannot take back the one byte in the transmit register.
- DRAIN and SET_LINE find out in steps of 20 ms that the line is idle.
- Nothing is saved for a suspend. `udi_channel_op_abort` is not acted on.

## Tests

`make check-qtest GROUP=cmsdk` with QEMU 8.2.2: `mps2-an385`, `mps2-an511`, `mps2-an505` and
`mps3-an547`. See the [test](../../tests/qtest/cmsdk/README.md).

The driver has not run on real hardware.
