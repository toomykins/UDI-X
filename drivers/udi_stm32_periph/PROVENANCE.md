# udi_stm32_periph provenance

Original UDI-X code under BSD-3-Clause.

The hardware facts are from the reference manual
[RM0090 Rev 23](https://www.st.com/resource/en/reference_manual/dm00031020.pdf)
(STM32F405 to F439): chapters 9 (SYSCFG), 12 (EXTI), 13 (ADC), 18 (TIM2 to TIM5)
and 28 (SPI). The STM32F2 has the same registers as far as QEMU's models of both
tell; its manual was not read. Linux 6.17 (`drivers/spi/spi-stm32.c` and the device
tree files) was read for facts about the F4's SPI and for the `compatible` names.
QEMU's `hw/ssi/stm32f2xx_spi.c`, `hw/adc/stm32f2xx_adc.c`,
`hw/timer/stm32f2xx_timer.c`, `hw/misc/stm32f4xx_exti.c`,
`hw/misc/stm32f4xx_syscfg.c` and `hw/misc/stm32f2xx_syscfg.c` (9.2) were read to
learn what the models do. No code was taken from either.

The children are handled by [common/gio](../common/gio/), as in this project's other
drivers of small devices. `timer.c` does not share code with other timer
drivers: this timer has a prescaler, 16 or 32 bits, and a reload register that the
others lack.

## Devices

| `compatible` | Device | Interface of its `udi_gio` child |
|---|---|---|
| `st,stm32f4-spi` | SPI master | [spi_gio.h](../common/spi/spi_gio.h), one child per chip select |
| `st,stm32f4-adc` | one converter | [adc_gio.h](../common/adc/adc_gio.h), new |
| `st,stm32-timers` | TIM2 to TIM5 | [timer_gio.h](../common/timer/timer_gio.h) |
| `st,stm32-exti` | EXTI lines 0 to 15, with SYSCFG as an optional second register set | [exti_gio.h](exti_gio.h), new |
| `st,stm32-syscfg` | SYSCFG alone, for the choice of ports | the same |

The names are Linux's, but its device tree does not have all that this driver needs.
There the converters are children of an `st,stm32f4-adc-core` node that has their
registers and interrupt, a timer has no interrupt, and SYSCFG is not part of the EXTI
node. A host that starts from Linux's tree must add this.

Attributes, besides those of the platform bus:

| Attribute | Device | Meaning |
|---|---|---|
| `plat_clock_frequency` | SPI, ADC, timer | the SPI's bus clock, the ADC's clock behind its divider, or the timer's clock. Without it the bind fails |
| `spi_num_cs`, `spi_cs<N>_max_hz`, `spi_cs<N>_compatible` | SPI | as in `spi_gio.h`. The default is one |
| `spi_cs<N>_on`, `spi_cs<N>_off` | SPI | values for the 32-bit register in register set N + 1: the port's BSRR with the pin's reset and set bit. A single chip select without them is the pin NSS |
| `adc_vref_millivolts` | ADC | reported to clients |
| `exti_first_irq` | EXTI | which of the node's interrupts is that of line 0, if others come first |

The firmware must have enabled the clocks, set the pins' functions, and the ADC's
common registers (divider, temperature sensor, battery).

## Decisions

- The SPI has no FIFO, so an interrupt per word would cost more than the wait. The
  driver polls, for at most about 64 us at a time, and lets a timer wait for words
  that take more than 16 us. Its interrupt is not used, nor that of the ADC, which
  three converters share.
- The ADC samples for the longest time, 480 cycles, because the driver does not know
  the impedance of the source.
- QEMU's ADC never sets a status flag. If the converter is on and shows neither
  that it has started nor that it is still to start, the driver takes the
  result and says so once in the log. By the manual a chip is never in that state.
- CCR1 of a timer holds the number of the current start. The interrupt list returns
  it, so that a late interrupt of an earlier start is not counted.
- An EXTI line is masked from its interrupt until the region has seen it. A
  bouncing pin cannot use up the interrupt control blocks.

## Limits

- No DMA, so an SPI word at a high rate waits for the CPU. No I2S, CRC, slave mode, TI
  mode, LSB first or loopback.
- No injected channels, sequences, triggers or watchdog of the ADC.
- TIM1 and TIM8 (four interrupts), TIM6 and TIM7 (no CCR1), and any timer without
  one-pulse mode are refused. TIM9 to TIM14 were not considered: those that have what
  the driver looks for would bind. No capture, compare or PWM.
- EXTI lines 16 and up are left alone. They belong to the RTC, USB and others.
- The bridge attaches interrupts 0 to 7 of a node only. The seven of these lines must
  be among them, so other interrupts of EXTI, which Linux's node lists too, belong
  behind them or in no node.
- SYSCFG's memory remap, Ethernet and compensation registers are not offered.
- SUSPEND is acknowledged but does nothing. A timer goes on, and the registers are
  not restored if the chip loses them.

## Open questions

- `adc_gio.h` and `exti_gio.h` are drafts with one user each. No metalanguage for
  either was found in the specifications or in this tree. EXTI could
  become part of a GPIO driver: what a client wants is the interrupt of a pin.
  QEMU has no GPIO for these chips to test that with.
- The names of the chip select attributes `spi_cs<N>_on` and `_off` are this driver's.
  With a GPIO service between drivers they would not be needed.

## Tests

`make check-qtest GROUP=stm32-misc` runs the driver against the models of QEMU 8.2.2 on
`netduinoplus2` and `netduino2`. Its
[README](../../tests/qtest/stm32-misc/README.md) lists the checks and where the models
differ from the chip.

Untested: real hardware. Also a client that leaves and another that binds while the
driver stays, and an unbind of one SPI client while another's hold is being ended: the
qtest host has no way to do either.
