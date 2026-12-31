# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
DEV="-fw_cfg name=opt/org.udi-x/pattern,file=pattern.bin -device vmcoreinfo"
[ "$ARCH" != x86_64 ] ||
  DEV="$DEV -device vmgenid,guid=3d1f6b2a-90c4-4e57-8a11-c2d3e4f50617"

prepare() { pattern 11 20000 > "$RUN/pattern.bin"; }

verify() {
  bindings udi_fwcfg 1
  result 7
  # Three binds with each fault, so that each check of the driver has said no.
  while read -r n why; do
    count "^udi_fwcfg: bind failed: $why\$" "$n" "refusals: $why"
  done <<EOF
3 no bus
6 no register mapping
6 not a fw_cfg device
3 DMA constraints refused
3 no DMA memory
3 the directory cannot be read
EOF
  count "^udi_fwcfg: DMA register ffffffff ffffffff, not used\$" 1 "absent DMA registers"
  # 0x3FE0 is what the keys have room for.
  count "^udi_fwcfg: .*, DMA, 16352 files, vmcoreinfo" 1 "directories without an end"
  count "^udi_fwcfg: DMA timed out, control " 1 "timeouts"
  count "^udi_fwcfg: DMA register, status " 2 "failed starts of DMA"
  count "^udi_fwcfg: DMA may not have ended, memory lost\$" 3 "drivers that left their memory"
  count "^udi_fwcfg: the host still has the note, memory lost\$" 1 "notes left behind"
}
