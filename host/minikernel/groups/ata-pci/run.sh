# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The PC has a PIIX3 IDE function of its own. piix4-ide uses the same ISA
# ports, so it needs a machine without one: q35.
if [ "$VARIANT" = piix3 ]; then
  MACHINE=pc ID=7010 IDE=ide
  DEV="-nodefaults"
else
  MACHINE=q35 ID=7111 IDE=ide4
  DEV="-nodefaults -device piix4-ide,id=ide4,bus=pcie.0,addr=4.0"
fi
[ "$VARIANT" != badimage ] || GUEST_FAILS=1
DRIVE=drive.py
. "$G/media.sh"
DEV="$DEV $MEDIA -device $CFDEV,bus=$IDE.0,unit=0 -device ide-hd,id=disk0,drive=disk,bus=$IDE.0,unit=1"
DEV="$DEV -device ide-cd,drive=cd,bus=$IDE.1,unit=0"

verify() {
  bindings udi_ata 1
  bindings scsimap 2
  bindings scsimap_cd 1
  want "^ata: 8086:$ID prog-if 0x80: primary legacy, secondary legacy, bus master IDE DMA\$" \
    "udi_ata on 8086:$ID"
  want "^ata: 3 devices, interrupts, " "interrupt attachment"
  want "^ata0\.0: 2003 sectors, LBA28, MWDMA" "CF card with multiword DMA"
  want "^ata0\.1: 3001 sectors, LBA48, UDMA" "disk with Ultra DMA"
  unchanged "$RUN/cd.img"
  if [ "$VARIANT" = badimage ]; then
    result 1
    want "^FAIL: CF card: block 1234, byte 300 is ff\$" "report of the wrong byte"
    unchanged "$RUN/cf.img"
    unchanged "$RUN/disk.img"
    return
  fi
  result 11
  count "^ata[01]: channel reset " 1 "channel resets"
  want "^ata0: channel reset #1 \(command 0xc8, " "reset of the primary channel"
  want "^ata: unbound\$" "driver unbind"
}
