# drivers/udi_gma950: provenance

Our own code: BSD 2-clause, "Copyright (c) 2026 the UDI-X port
authors."  No source file was copied whole; the mode-set sequences were
translated from i915 (MIT, below) on 2026-12-19, when the owner lifted
the read/copy restriction.

## What it is written from

- **Intel's public "Intel 945 Express Chipset Family Programmer's
  Reference Manual, Volume 3: Display Registers"**: register offsets and
  fields for DPLL/FP, pipe timing, PIPECONF, display planes, LVDS, ADPA,
  panel power sequencing, BLC_PWM_CTL, GMBUS, PORT_HOTPLUG, VGACNTRL, and
  the mode-set order.  Also the "Mobile Intel 945 Express Chipset Family"
  datasheet for the IGD configuration registers GGC (0x52, GMS field),
  BSM (0x5C) and LBPC (0xF4).
- **i915 / inteldrm** (Linux `drivers/gpu/drm/i915`, OpenBSD and FreeBSD
  `inteldrm`):
  - The register and bit names in `gma950_hw.h` follow `i915_reg.h`, so
    the two can be compared.
  - Taken from there and not from the PRM:
    - the gen3 (i9xx) PLL limits (dot 20-400 MHz, VCO 1.4-2.8 GHz,
      N 1-6, M 70-120, M1 8-18, M2 3-7, P1 1-8, P2 14/7 for LVDS and
      10/5 for DAC, LVDS dual channel above 112 MHz, M1 > M2);
    - "LVDS pins powered before the PLL";
    - the VBT layout (`intel_bios.h`): "$VBT" header, BDB, blocks 40, 41
      and 42.
  - The i915 files involved (`i915_reg.h`, `intel_display.c`,
    `intel_dpll.c`, `intel_lvds.c`, `intel_bios.h`, `intel_gmbus.c`)
    carry the MIT licence.
  - These are facts and an order of operations, reproduced from
    knowledge of that code. No specific upstream commit was consulted
    in this session.
  - Every value is listed in DISPLAY_STATUS.md as "to verify on the
    EeePC" where hardware must confirm it.
- **VESA EDID 1.3 and DMT** for the EDID parser and mode table (in
  meta/display/udi_x_display_edid.h).

## Translated from i915 (MIT), 2026-12-19

From Linux 6.17.7 `drivers/gpu/drm/i915/display/` (MIT licence: "Copyright ©
2006-2007 Intel Corporation, Copyright (c) 2006 Dave Airlie" for
intel_lvds.c, "Copyright © 2020 Intel Corporation" for intel_dpll.c, and
Intel Corporation for intel_display.c, intel_pps.c, intel_pfit.c).  Their
permission notice, which must accompany the translated portions:

```
Permission is hereby granted, free of charge, to any person obtaining a
copy of this software and associated documentation files (the "Software"),
to deal in the Software without restriction, including without limitation
the rights to use, copy, modify, merge, publish, distribute, sublicense,
and/or sell copies of the Software, and to permit persons to whom the
Software is furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice (including the next
paragraph) shall be included in all copies or substantial portions of the
Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
DEALINGS IN THE SOFTWARE.

Authors:
	Eric Anholt <eric@anholt.net>
     Dave Airlie <airlied@linux.ie>
     Jesse Barnes <jesse.barnes@intel.com>
```


| ours (gma950.c)           | i915                                          |
|---------------------------|-----------------------------------------------|
| `s_disable`               | `i9xx_crtc_disable` order; `intel_disable_lvds` (PP off, wait PP_ON clear, port off); `i9xx_pfit_disable`; pipe-off wait: gen3 has no state bit (`intel_wait_for_pipe_off` uses the scanline) |
| `s_pll_on`                | `i9xx_enable_pll`: FP0/FP1, DPLL with VGA mode on then off, 150 us, rewrite, three more writes "for luck" |
| `s_enable`                | `i9xx_crtc_enable` order; `intel_pre_enable_lvds` (port value: pipe select, A0-A2/CLKA, keep A3, dual from the firmware, no border, sync polarity); `intel_enable_lvds` (port, PP on, wait PP_ON, 5 s) |
| `s_vga_off`               | `intel_vga_disable` (intel_vga.c): SR01 screen off, 300 us, VGACNTRL disable, posting read; then the MSR RAM-enable bit cleared, as the earlier i915_disable_vga_mem (MSR read 0x3cc, write 0x3c2) |
| `s_watermarks`            | `i9xx_update_wm` / `intel_calculate_wm` (i9xx_wm.c): 945GM FIFO watermarks from DSPARB, 5 us latency, 64-byte lines, guard 2, floor 8, burst 1 |
| bind, PP_CONTROL unlock   | `intel_pps_unlock_regs_wa` (0xABCD in bits 31:16) |
| `pll_values` dual/single  | `i9xx_select_p2_div` (LVDS keeps the firmware's channel mode) |
| firmware DPLL reuse       | `i9xx_dpll` SSC reference (`PLLB_REF_INPUT_SPREADSPECTRUMIN`); the frequency is VBT-only (`intel_bios_ssc_frequency`), so the native mode keeps the firmware's DPLL |

No GPL code is involved.  The licence rules for Linux-derived files
(GPL headers, own directory) do not apply.
