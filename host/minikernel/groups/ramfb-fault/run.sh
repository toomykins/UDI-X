# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
DEV="-vga none -device ramfb,id=ramfb"
DRIVE=../ramfb/drive.py
[ "$ARCH" != x86_64 ] || MACHINE=q35

verify() {
  bindings udi_fwcfg 1
  bindings udi_ramfb 1
  bindings screenmap 1
  result 5
  count "^screenmap: the driver has lost the mode\$" 1 "events after a resume that failed"
  count "^udi_ramfb: bind failed: no answer from fw_cfg\$" 2 "refusals to bind"
  count "^udi_fwcfg: DMA timed out, control " 1 "timeouts"
  # only the last unbind, as udi_fwcfg refuses all requests by then
  count "^udi_ramfb: the screen may show memory that is free\$" 1 "warnings at the end"
}
