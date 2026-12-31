# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The framebuffer is always at 0xE0000000. -vga none stops QEMU from adding a
# display of its own. The guest is told the size of the video memory, as a
# table of ISA devices would have it.
DRIVE=drive.py
MB=8
CARD=isa-vga
case $VARIANT in
  "")      ;;
  small)   MB=4 ;;
  # On q35 the VGA's window at 0xA0000 hides SMRAM, and SeaBIOS then hangs in
  # its first SMI. That is QEMU's doing.
  big)     MB=64 MACHINE=q35,smm=off ;;
  # A PC without PCI. Its own processor is a 486.
  isapc)   MACHINE=isapc OPTIONS="$OPTIONS -cpu qemu64" ;;
  # A VGA with no DISPI, and nothing at 0xE0000000.
  nodispi) CARD=isa-cirrus-vga DRIVE= ;;
esac
[ $CARD != isa-vga ] || SIZE=,vgamem_mb=$MB
DEV="-vga none -device $CARD,id=vga$SIZE -fw_cfg name=opt/org.udi-x/vram,string=$MB"

verify() {
  want "^isa 5043:0900 reg0 mem e0000000\+$(printf %x $((MB << 20))) reg1 io 1ce\+4 reg2 io 3c0\+20" \
    "ISA device"
  if [ "$VARIANT" = nodispi ]; then
    bindings bochsfb 0
    bindings screenmap 0
    want "^bochs: no DISPI interface " "reason for the refusal"
    result 1
    return
  fi
  bindings bochsfb 1
  bindings screenmap 1
  want "^bochs: 5043:0900 VGA core, class 030000, $((MB << 10)) KiB VRAM, max 16000x12000, " \
    "description of the device"
  result 14
}
