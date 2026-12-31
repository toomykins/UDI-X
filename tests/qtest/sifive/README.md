# sifive

The devices of SiFive's FU540 and FE310 on QEMU's `sifive_u` and `sifive_e`, and the DMA
engine on `microchip-icicle-kit`.

    make check-qtest GROUP=sifive

## UART

[`udi_sifive_uart`](../../../drivers/udi_sifive_uart/PROVENANCE.md), both UARTs of both
boards. The test holds the other end of the line.

* 1 to 4096 bytes pass each way and are compared at the far end. The driver's
  counters agree. Interrupts arrive, and nothing waits for the driver's 20 ms poll.
* A client that does not read loses nothing of 12000 bytes. With XON/XOFF the driver
  stops and restarts the far end, and the far end the driver. DRAIN times out while
  the output is stopped.
* Nine impossible line settings and four other requests are refused. The divisor
  and stop bits of four possible ones are read back from the registers.
* SET_LINE waits while the transmitter is busy. If the client leaves meanwhile, the
  old rate stays.
* With a transmitter that never has room, FLUSH aborts what waits, and unbind
  returns every request. FLUSH also empties the receiver.
* An interrupt of another device is not claimed.
* A device whose registers read as all ones is reported as gone and not bound
  again, and one whose reserved bits are set is not bound either.
* `uart-polled` has no interrupt. `uart-choice` offers three descriptions with a
  useless clock or too few registers before a good one.

The model has no baud rate, its transmitter always has room, and it never
overruns. The states "full" and "not empty yet" are injected.

## GPIO

[`udi_sifive_gpio`](../../../drivers/udi_sifive_gpio/PROVENANCE.md) on the 16 pins of
`sifive_u` and the 32 of `sifive_e`. qtest reports the outputs of the model and
drives its inputs.

* Each pin goes high and low by itself, patterns go to all pins at once, and after
  each of 600 random changes of level, function and pull-up the lines and
  registers of all pins are as they should be.
* A pin that firmware inverted, and an output whose input is off, have the right
  level.
* Pin 10 of `sifive_u` resets the board when it goes low. It becomes a high output
  without a reset, and a low level then causes one.
* Pull-ups show on open inputs. 40 patterns driven from outside are read back.
* 15 impossible requests are refused and change nothing.
* Unbinding and binding change no pin. Unbinding with 12 requests answers each one,
  and the pins show which were carried out.
* Too few registers, 33 pins, and bits where no pins are: not bound.

The model stores the IOF registers and does not route pins by them, so
alternate functions are checked in the registers only.

## SPI

[`udi_sifive_spi`](../../../drivers/udi_sifive_spi/PROVENANCE.md) on the two controllers
of `sifive_u` that have a device. The test speaks the devices' protocols.

* `u-sdcard`: an SD card is initialised, read with its checksums, and written. The
  image then has the new block and no other change.
* `u-flash`: reads of 1 to 20001 bytes are what the image has. A sector is erased and a
  page programmed, and the image shows both and nothing else. Words of 6, 16 and 32
  bits arrive as they should.
* The `spi-` cases see the chip select line itself. They cover clock and format
  settings, impossible requests, and a transfer that is stuck, a busy controller, one
  that is gone, a foreign interrupt, foreign data in the FIFO and lost interrupts.
* `spi-probe`: wrong registers and wrong descriptions are not bound and not changed.
  Unbind puts back the settings of the firmware.
* `spi-unbind`: with a stuck transfer and 8 more waiting, and at 12 moments of one that
  works, each request ends and the chip is let go.

## PWM

[`udi_sifive_pwm`](../../../drivers/udi_sifive_pwm/PROVENANCE.md) on both PWMs of
`sifive_u`. The model has no output pins. Its interrupt lines rise when the outputs do, and
the test reads those.

* The outputs of a single period and of a repeating wave rise when they should, to
  2 us, or never. The end of a single period is noticed.
* 10 periods take the right time. A changed high time does not disturb the period.
* 8 periods from 6 ns to 4.3 s give the right scale and comparators.
* Impossible requests change no register. A period that never ends, a device that is
  gone and comparators that are too narrow give errors.
* A repeating wave survives unbind and bind. Unbind ends a single period.

The lines of the model fall only at the next write to its configuration, so the falling
edges are untested. The driver uses no interrupts.

## PDMA

[`udi_sifive_pdma`](../../../drivers/udi_sifive_pdma/PROVENANCE.md) on `sifive_u` and
`microchip-icicle-kit`. The window is a part of the L2 cache's memory. The test reads and
writes that itself.

* Each of the four channels reads and writes 11 pieces of 1 to 65536 bytes at even
  and odd addresses. The memory in and behind the window is compared as a whole.
* Three transfers wait on each channel at the same time. Each part gives one interrupt.
* Errors that the registers report, a short transfer, a length that is not taken, a lost
  interrupt, a foreign one, an error interrupt out of the blue, and a channel that is
  stuck or gone. The others still work.
* Unbind with 48 requests, one of them stuck for 1.5 s, answers all and waits for the
  channel.
* A channel in use, too few registers or interrupts, and no window: not bound.

## Watchdog

[`udi_sifive_wdt`](../../../drivers/udi_sifive_wdt/PROVENANCE.md) on `sifive_e`. QMP tells
when the model's watchdog expires.

* Settings for ten times from 10 ms to 18 hours, in the registers. It expires after five
  of them, to within the 10 ms steps in which the test lets time pass.
* It does not expire while it is pinged or after STOP. It goes on without a driver, and
  the next one finds it running.
* RESET_NOW resets the machine after 9.8 ms.
* Suspend stops it, holds requests, and resume starts it with the full time, also if the
  registers were lost. Unbind while suspended answers all requests.
* Registers that do not keep a value or are gone, a watchdog that is used as a timer, too
  few registers and an impossible clock.

The model drops fractions of a tick when it looks at its counter. With qtest's exact time
it then never expires, unless the time is a multiple of 64 ticks. The test waits only for
such times.

## OTP memory

[`udi_sifive_otp`](../../../drivers/udi_sifive_otp/PROVENANCE.md) on `sifive_u`.

* All 16 KiB and eight parts of them, compared with the image behind the memory. The
  serial number is the one on QEMU's command line.
* A blank memory, in which the test then programs three bits past the driver.
* Requests that are out of range, uneven or want to write, registers that do not work, a
  memory that somebody else is programming, and too few registers.
* Unbind with two reads on their way.

## Clocks and resets

[`udi_sifive_prci`](../../../drivers/udi_sifive_prci/PROVENANCE.md) on `sifive_u` and
`sifive_e`. In QEMU nothing depends on these registers. The test sets them past the
driver, works out the rates by hand and sees the driver's writes in QEMU's trace.

* All rates in three clock trees of the FU540 and seven of the FE310.
* The Ethernet clock and reset and the FE310's oscillators, each with two consumers that
  hold them. Other bits of the registers stay.
* Rates of the Ethernet PLL: the setting from the manual, and 12 rates against a search
  through all settings. The clock is off while the PLL locks.
* A clock whose PLL failed comes back with the next rate that works, or with ENABLE.
* A PLL and an oscillator that are slow or never ready, and a register that does not
  change.
* What the CPU and the memory need cannot be switched. Wrong grants and requests are
  refused.
* Unbind while one request waits for the PLL and seven behind it.
