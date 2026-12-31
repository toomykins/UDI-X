# stm32-misc

[`udi_stm32_periph`](../../../drivers/udi_stm32_periph/PROVENANCE.md) on `netduinoplus2`
(STM32F405) and `netduino2` (STM32F205): QEMU's `stm32f2xx-spi`, `stm32f2xx-adc`,
`stm32f2xx-timer`, `stm32f4xx-exti`, `stm32f4xx-syscfg` and `stm32f2xx-syscfg`. The test
is the client of every child.

    make check-qtest GROUP=stm32-misc

| Case | Checks |
|---|---|
| `flash`, `flash-f205` | A W25Q80BL at the board's last SPI controller. ID, reads of up to 65535 bytes against the image, words of 16 bits, and a programmed page. The image has the page and nothing else changed |
| `spi` | Modes, clocks and word sizes set the right bits of CR1. Refused requests change nothing. A hold keeps the device selected while a request for the other waits. NSS as an output. With injected status values: a word that is late or never comes, an overrun, a mode fault, a controller that stays busy or is gone. It works afterwards |
| `spi-unbind`, `spi-f205` | Unbinds of the client and of the driver during transfers end every request and free the bus. The driver binds again |
| `adc`, `adc-more`, `adc-f205` | Three or four converters. 3800 conversions on each have the right value, channel, size and time. With injected values: a status flag as on the chip, a late start, a late and a missing end, an impossible result, a converter that goes off or is gone. An unbind with requests waiting |
| `edges` | 256 changes of 16 pins with each choice of edges, by interrupts. Lines 16 and up are untouched. Port A or B, 16 lines at once, an edge on the heels of another, refused requests, SYSCFG and EXTI that take no values, unbind |
| `edges-later` | EXTI without SYSCFG and with another interrupt before its own |
| `ports`, `ports-f205` | SYSCFG alone. 200 changes of lines and ports, which stay after the unbind |
| `timers`, `timers-f205` | Four timers at once from 20 us to 10 ms, repeating and once. 24 repeated expiries and 8 single ones, each within 40 us of its time |
| `timers-more` | READ during a period, STOP, refused requests. An expiry whose interrupt is held up counts once and for its own start only. Unbind while all run |
| `timers-long` | 5 s, and the longest period |
| `timer-settings` | PSC, ARR and the reported period for 900 periods at clocks of 84 and about 24 MHz, against 128-bit arithmetic. One timer has 16 bits, by an injected value. One without one-pulse mode, also injected, is refused |
| `absent` | Devices without a clock, without a clock rate, with the wrong interrupts, whose fourth interrupt cannot be attached, or whose `exti_first_irq` is too high do not bind. A working one next to them does |

`make check-qtest-faults GROUP=stm32-misc` withholds interrupts, changes a bit of the
flash image, makes a conversion behind the driver's back, connects a line to another
port, moves a pin once more, and sets a timer's counter ahead. Each run must fail.

## Where QEMU 8.2.2 differs from the chip

The test computes what the model does. These are not checks of the chip's behaviour.

- **SPI.** A read of DR sends the word that came back once more. So each word is on the
  bus twice, and the driver gets the answer to the second. The test knows what a flash chip
  answers to that. The model has no interrupts, ignores SPE, clock and mode, and
  transfers take no time.
- **Chip selects.** QEMU has no GPIO for these chips. The registers that select a device
  are words in RAM, and the test checks them. It moves the flash chip's select line
  itself, around each transfer. The flash chip is not on the real boards.
- **ADC.** No status flags, and each conversion returns the last value plus 7,
  whatever the channel. The three more converters of `adc-more` are not on the chip.
- **Timers.** All have 32 bits, and a period is ARR clocks and not ARR + 1. The clock is
  1 GHz. The first expiry is late by the time since QEMU has started, and each of the next
  by as much again as the one before. The test expects that. One-pulse mode does not
  stop the timer; the driver's interrupt list does.
- **EXTI.** An unmasked line interrupts at both edges, whatever RTSR and FTSR say, but
  only the chosen one sets PR. The driver does not claim the other. SWIER does nothing.
- **SYSCFG.** A pin of any port but A makes the F405's model abort QEMU
  (`stm32f4xx_syscfg_set_irq: assertion failed: (icrreg < SYSCFG_NUM_EXTICR)`, tried by
  hand with `set_irq_in`). So only the pins of port A are moved. That port B is
  chosen shows in PA9 doing nothing. The F205 has no EXTI in QEMU, so its ports are
  registers only.
