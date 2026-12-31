# udi_sm501 provenance and status

A `udi_x_display` 0.91 (draft) driver for the display controller of the Silicon Motion SM501, on
PCI and on the platform bus. Original code, BSD-3-Clause. The interpreter of register
scripts follows the one of this tree's own `udi_ati`. Nothing was copied from Linux or QEMU.

## Sources

- Silicon Motion, *SM501 MMCC Databook*, version B-1 of June 2003: registers, clocks and how
  to change them, limits of the timing, I2C. The databook of the SM502, for its differences.
- The sources of QEMU 9.2.50 (`hw/display/sm501.c`, `hw/sh4/r2d.c`, `hw/ppc/sam460ex.c`), read for
  facts: what the model leaves out, addresses, and the register for the size of the memory.
- The sources of Linux 6.17.7 (`drivers/mfd/sm501.c`, `drivers/video/fbdev/sm501fb.c`,
  `arch/sh/boards/mach-r2d/setup.c`), read for facts: `smi,sm501` and its two register sets, the
  order and pauses of the panel's power, that bit 31 of an address register is written as 1
  for a flip, and that the USB host uses the last 256 KiB of the memory.
- VESA's timings, from `udi_x_display_edid.h`.

## What it matches

PCI 126f:0501, and `compatible` `smi,sm501`. The driver also checks the chip's own ID register.
The SM502 has the same IDs and a third PLL, which the driver deselects. It should work like an
SM501. Nobody has tried it.

| | |
|---|---|
| Register set 0 | The chip's memory, 2 to 64 MiB. A client may map it |
| Register set 1 | The registers, at least the first 0x81000 bytes |
| `panel_width`, `panel_height` | Only on the platform bus: the size of a panel, if there is one |

The last two are names of this driver, as `udi_x_platform` 0.9 has none for a panel. It needs a
decision there. A panel needs a size with a VESA timing.

## How it works

- Connector 0 is the CRT, connector 1 the panel. Each has a pipe and a picture of its own.
- XRGB8888 and RGB565, up to 1280x1024. A line has no gap: the chip could leave one, QEMU
  cannot show it, so it is refused.
- Pixel clocks are 288 or 336 MHz divided by 1 or 3 (5 on the panel), a power of two and 2.
  If firmware has set the second PLL to another rate, the driver uses that. A mode is offered if a
  clock is within an eighth, with the refresh rate that results. So 1280x1024 at 60 Hz needs a
  second PLL of 240 MHz, and is otherwise missing.
- A clock changes as the databook asks: in the power mode that is not in use, the source
  before the divider, with 17 ms after each. The driver does not check that the chip took it,
  because QEMU always reads back the values of a reset.
- The EDID comes over the chip's I2C master with three tries, at bind and for each connector
  request. Without one the monitor's state is "unknown".
- A flip ends when the chip no longer reports it as pending, after 100 ms with
  `UDI_STAT_HW_PROBLEM`. The databook has an interrupt for the vertical blank. QEMU does not, so
  the driver polls and has no vertical blank events.
- DPMS, "off" and a suspend blank the CRT, leave out the syncs and switch the DAC off. They also
  select 8 bits a pixel with a black palette, because QEMU knows none of the others.
- An unbind leaves the picture on. It is in the chip's memory, and nothing of the driver's is
  behind it.

## The rest of the chip

- The USB host and the serial ports are devices of their own on a platform bus, for `udi_ohci`
  (`generic-ohci`) and `udi_uart16550` (`ns16550a`). The USB host reaches the chip's memory
  only. There `udi_sm501` leaves the last 256 KiB alone, and does not report them.
- They have gates and clocks in the registers of this driver, which does not switch them. A
  parent that hands out these parts, as Linux has, is an open question.
- `udi_x_display` has no operation for the 2D engine, the video layers and the cursor. The driver
  switches the layers off. The I2C master is used for the EDID only.

## Tested

QEMU 8.2.2, `make check-qtest GROUP=sm501`: `sysbus-sm501` on `r2d` with a little- and a big-endian
SH-4, `sm501` on `sam460ex` and `g3beige`. The [README](../../tests/qtest/sm501/README.md) lists the
checks and what the test adds to QEMU. The driver compiles without warnings for the targets of
`tests/freestanding.sh`. It has not run on a real SM501. Clocks, syncs, the panel's power and the
time of a flip have only met the test's idea of the databook.
