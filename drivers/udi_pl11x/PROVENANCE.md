# udi_pl11x provenance and status

A `udi_x_display` 0.91 (draft) driver for the Arm PrimeCell colour LCD controllers PL110
and PL111, on the platform bus. Original code, BSD-3-Clause. Nothing was copied from
Linux, QEMU or another driver.

## Sources

- Arm, *PrimeCell Color LCD Controller (PL110) Technical Reference Manual*, DDI 0161E, and
  *(PL111)*, DDI 0293C: registers, timing fields, interrupts, power sequence.
- Arm, *Versatile Application Baseboard* user guide, DUI 0225D, and *RealView Platform
  Baseboard for ARM926EJ-S* user guide, DUI 0224I (the Versatile PB): the register `SYS_CLCD`,
  and that the control and interrupt mask registers change places in this PL110.
- The sources of QEMU 9.2.50 (`hw/display/pl110.c`, `hw/misc/arm_sysctl.c` and the boards) and of
  Linux 6.17.7 (`drivers/gpu/drm/pl111`, the device tree binding and board files), read for
  facts: how a 5:6:5 picture is reached on the Versatile, addresses and interrupts of the
  boards, and what QEMU leaves out.
- VESA's timings for 640x480, 800x600 and 1024x768 at 60 Hz.

## What it matches

`compatible` `arm,pl110` or `arm,pl111`. The driver reads the identification registers and
refuses anything but these two parts by Arm.

| | |
|---|---|
| Register set 0 | The controller, 4 KiB |
| Register set 1 | Only on Versatile boards: the word `SYS_CLCD` of the system registers |
| Interrupt 0 | The combined interrupt. Without it the driver polls and has no vertical blank events |
| `plat_clock_frequency` | The rate of CLCDCLK. Required |

| Variant | Formats |
|---|---|
| PL110 | XRGB8888. Its 16 bits are 1:5:5:5, which `udi_x_display` 0.91 does not have |
| PL110 of the Versatile | XRGB8888, RGB565 |
| PL111 | XRGB8888, RGB565 |

## How it works

- The pictures are in 32-bit DMA memory that the driver allocates at bind, two of the
  largest mode. No register set has it, so a client cannot map it. Pixels come with flushes.
- It offers those of the three VESA modes whose pixel clock CLCDCLK divided by a whole number
  meets within 1/16, and reports the clock that results. It accepts other timings that fit
  the registers and the clock. The controller has no line length, so `pitch` is always the
  width.
- Modesets and flips end when the controller has taken over the new address (LNBU), after
  200 ms with `UDI_STAT_HW_PROBLEM`. A failed flip restores the old address, and a failed
  modeset leaves the display off.
- The panel's signals start 20 ms before its power and end 20 ms after it.
- A client's unbind leaves the picture on. The driver's own unbind switches the controller off
  before it frees the memory, but only if it shows that memory: a picture of the firmware stays.
- SUSPEND switches the display off and RESUME programs it again. Requests wait in between. If
  the controller does not run again, the resume fails and the client gets an event with
  `UDI_X_DISPLAY_EVF_STATE_LOST`.

## Tested

QEMU 8.2.2, `make check-qtest GROUP=pl11x`: `versatilepb` (`pl110_versatile`), `integratorcp`
(`pl110`) and `vexpress-a9` (two `pl111`). The [README](../../tests/qtest/pl11x/README.md) lists
the checks. The driver compiles without warnings for the targets of `tests/freestanding.sh`.

## Not tested, and limits

- No real hardware, and no run on an Arm or big-endian CPU.
- QEMU ignores the clock, the porches and the polarities, so only the register values were
  checked, not a signal. It latches a new address at once, never reports a bus error or an
  underflow, and has no caches. Bus errors and missing frames were injected.
- A bus error is noticed during a modeset or flip only. At any other time the picture stops
  until the next one.
- Red and blue at 32 bits on a real Versatile. The driver sets the PL110's BGR bit, as the manual
  has it and as QEMU does it. Linux leaves the bit clear there for both orders of the colours.
- One TFT panel or converter: no passive or dual panels, no palette, no use of the PL111's
  hardware cursor.
- The connector's type and state are unknown. There is no EDID, although some boards have
  one on an I2C bus.
- Limits of a board on memory bandwidth, or framebuffer memory of its own (`memory-region`
  in a device tree), are not visible to the driver. The dividers of some boards are said not to work;
  there CLCDCLK has to be the pixel clock.
- The Integrator/CP's own multiplexer (`CM_CTRL`) is left as the firmware set it.

## Open questions

- Device trees put `SYS_CLCD` in a system controller node and not into the display's. Register
  set 1 is a convention of this driver, which the OS has to follow: a Versatile's PL110
  described without it looks like an ordinary one, and would be programmed wrongly.
- CLCDCLK is often adjustable. The driver takes it as fixed, as it has no way yet to
  ask for a rate.
- `udi_x_display` has no 1:5:5:5 format, and no way to offer scanout memory outside a
  register set to a client that wants to map it.
