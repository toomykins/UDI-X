# udi_exynos_fimd provenance and status

A `udi_x_display` 0.91 (draft) driver for the FIMD, the display controller of the Samsung
Exynos 4210, on the platform bus. BSD-3-Clause. The request queue, power management and bind
code come from this project's `udi_pl11x`, the rest is new. Nothing was copied from Linux or
QEMU.

## Sources

Samsung's manual was not at hand. The hardware facts come from reading:

- Linux 6.17.7: `include/video/samsung_fimd.h`, `drivers/gpu/drm/exynos/exynos_drm_fimd.c`,
  `drivers/video/fbdev/s3c-fb.c` and the device tree binding `samsung,fimd.yaml`: registers and
  fields, what takes effect between frames, the protect bit, how the output is switched off,
  the interrupts.
- QEMU 9.2.50, `hw/display/exynos4210_fimd.c` and `hw/arm/exynos4210.c`: what the model does,
  addresses and interrupts. QEMU 8.2.2 was then checked by running it.
- VESA's timings for 640x480, 800x600 and 1024x768 at 60 Hz. Those for 1024x600 and 800x480
  are common ones, not a standard's or a certain panel's.

## What it matches

`compatible` `samsung,exynos4210-fimd`. Later FIMDs have registers in other places.

| | |
|---|---|
| Register set 0 | The controller. The driver uses the first 512 bytes |
| Interrupt 1 | The one for frames. 0 (FIFO) and 2 (system interface) are not used, their order is that of device trees. Without 1 the driver polls and has no vertical blank events |
| `plat_clock_frequency` | The rate of SCLK_FIMD. Required |

The FIMD has no identification register. The driver refuses a controller that does not keep
a value in its interrupt control register.

## How it works

- XRGB8888 and RGB565 in window 0. The other four windows are off.
- The pictures are in 32-bit DMA memory that the driver allocates at bind, two of the
  largest mode. No register set has it, so a client cannot map it. Pixels come with flushes.
- It offers those of its five modes whose pixel clock SCLK_FIMD divided by a whole number
  meets within 1/16, and reports the clock that results. It accepts other timings that fit
  the registers and the clock, and lines with a gap between them.
- A display is at least 128 pixels wide. Linux gives narrower pictures shorter DMA bursts.
- Each wait for a frame has a number, by which an interrupt from before it is told apart. It is in
  the FIFO level field of `VIDINTCON0`, which has no use while the FIFO interrupt is off.
- Modesets and flips end with the interrupt at the end of a frame, after 200 ms without
  one with `UDI_STAT_HW_PROBLEM`. A failed flip restores the old address, and a failed
  modeset leaves the display off.
- Switching off lets the frame end, and stops the controller at once only after 200 ms without
  a frame. The driver frees its memory after that.
- A client's unbind leaves the picture on, and so does the driver's if it is a picture of
  the firmware. The polarity of the data enable and clock signals stays as the firmware set
  it, because only the board knows it.
- SUSPEND switches the display off and RESUME programs it again. Requests wait in between. If
  the controller does not run again, the resume fails and the client gets an event with
  `UDI_X_DISPLAY_EVF_STATE_LOST`.

## Tested

QEMU 8.2.2, `make check-qtest GROUP=exynos-fimd`: `smdkc210` and `nuri` of `qemu-system-arm` and
`nuri` of `qemu-system-aarch64`. The [README](../../tests/qtest/exynos-fimd/README.md) lists the
checks. The driver compiles without warnings for the targets of `tests/freestanding.sh`.

## Not tested, and limits

- No real hardware, and no run on an Arm CPU.
- QEMU draws a frame only when its user interface or a screendump asks for one. With
  `-display none` a guest gets no frame interrupts, so modesets fail there after 200 ms.
  The test makes the model draw 60 frames a second.
- QEMU ignores the clock, porches, polarities, channel enable bits and the picture's end address,
  so for these only the register values were checked. It never reports a FIFO underrun.
- The clock select bit of `VIDCON0` is set, for SCLK_FIMD. Linux sets it only for the older
  S5PV210 and S3C64xx, so it may be without effect here.
- The failure of the memory allocation at bind. The test host cannot make one fail. It was forced
  in the driver once, and the unbind left nothing behind.
- A FIFO underrun goes unnoticed. The driver does not enable that interrupt.
- A parallel RGB panel only. An I80 (command mode) panel, blending, the other windows,
  palettes and colour keys are not supported.
- The panel, its power and its backlight are the board's. The connector's type and state are
  unknown, and there is no EDID.

## Open questions

- Before Linux uses the controller it sets a bypass bit in the system registers
  (`samsung,sysreg`), and the clocks, pins, power domain and system MMU. Here the OS or the
  firmware has to do all that. A platform description has no way yet to give a driver a
  register of another block.
- Device trees describe the panel's timing in another node. A driver cannot see that, so it offers
  common modes. A client that knows the panel should set its timing.
- SCLK_FIMD is adjustable. The driver takes it as fixed, as it has no way yet to ask for a rate.
- `udi_x_display` has no way to offer scanout memory outside a register set to a client that
  wants to map it.
