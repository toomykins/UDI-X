# udi_cmsdk_wdt provenance

Original code for this port (BSD-3-Clause): the APB watchdog of Arm's Cortex-M System Design
Kit (CMSDK) and the watchdog of Luminary's, later TI's, Stellaris microcontrollers, as a
provider of the `udi_x_wdt` 0x091 draft. The skeleton comes from this project's
`drivers/udi_sifive_wdt`.

## Sources

- "Stellaris LM3S6965 Microcontroller Data Sheet", Rev. I, Texas Instruments, chapter 10.
- Zephyr's `wdt_cmsdk_apb.c`, for the registers and the name `arm,cmsdk-watchdog`.
- QEMU's `hw/watchdog/cmsdk-apb-watchdog.c` and `hw/arm/mps2*.c`, read for the ID registers
  and for how the boards are wired.

The CMSDK's manual, ARM DDI 0479, could not be downloaded. Nothing here has been compared
with it. No code was taken from Zephyr or QEMU. The name `ti,stellaris-wdt` is ours.

## What the platform has to provide

- Register set 0, 4 KiB, 32-bit accesses.
- `plat_clock_frequency`: the rate of the watchdog's clock, 2 kHz to 1 GHz. The driver does
  not follow a change of it. On Stellaris it is the system clock.
- On Stellaris the clock gate of the watchdog has to be open (RCGC0). Without it an
  access faults.

## Behaviour

- The counter has to reach zero twice before the reset. So the driver loads half of the
  timeout. Times are 10 ms to 343 s at 25 MHz, in steps of 1 ms.
- At the first zero, half way, the watchdog asserts its interrupt until the next ping. The
  driver has no use for it. On `mps2-an385` this is the NMI: an operating system there
  has to ping within half of the timeout, or its handler has to ignore the NMI.
- The registers are locked but for the moment of a write, and read back after each
  request. If they differ, the request fails with `UDI_STAT_HW_PROBLEM`.
- The Stellaris watchdog cannot be stopped before the next reset. The driver does not offer
  STOP for it, and refuses to suspend while it runs.
- CMSDK: suspend stops the watchdog, and resume starts it again.
- One that counts without being allowed to reset the system is somebody's timer. On
  Arm's design the driver leaves it alone until START, STOP or SET_TIMEOUT. A Stellaris one
  is refused, as it cannot become a watchdog any more.
- Unbind leaves the watchdog as it is, by the rules of `udi_x_wdt`.

## Limits

- The cause of the last reset is unknown to these devices.
- The bit that stalls the Stellaris watchdog while a debugger halts the CPU is left as it is.
- QEMU 8.2.2 counts while the watchdog is off. If one that is off is not touched for as long
  as its timeout, the next START resets the machine at once. That is 343 s after a reset at
  25 MHz, or the last timeout after a STOP. The data sheet says that enabling the interrupt
  starts the counter, and newer QEMU does so. The driver cannot avoid it.

## Tests

`make check-qtest GROUP=cmsdk` with QEMU 8.2.2: `cmsdk-apb-watchdog` on `mps2-an385` and
`mps2-an505`, `luminary-watchdog` on `lm3s6965evb`. See the
[test](../../tests/qtest/cmsdk/README.md).

The driver has not run on real hardware.
