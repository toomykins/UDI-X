# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The guest tells the displays apart by their slot: 10 VGA, 11 secondary-vga,
# 12 bochs-display. -vga none stops QEMU from adding one of its own.
VGA="-device VGA,id=vga,addr=10"
SECOND="-device secondary-vga,id=secondary,addr=11"
DRIVE=drive.py
case $VARIANT in
  "")        DEV="$VGA,xres=1152,yres=864" ;;
  secondary) DEV="$SECOND,vgamem_mb=64,big-endian-framebuffer=on,xres=3840,yres=2160,refresh_rate=30000" ;;
  bare)      DEV="$VGA,romfile=,edid=off,qemu-extended-regs=off,vgamem_mb=4" ;;
  three)     DEV="$VGA $SECOND -device bochs-display,id=bochs,addr=12"
             [ "$ARCH" != x86_64 ] || MACHINE=q35 ;;
  nommio)    DEV="$VGA,mmio=off" DRIVE= ;;
esac
DEV="-vga none $DEV"

verify() {
  case $VARIANT in
    "")        bindings bochsfb 1; bindings screenmap 1; result 13 ;;
    secondary) bindings bochsfb 1; bindings screenmap 1; result 14 ;;
    bare)      bindings bochsfb 1; bindings screenmap 1; result 13 ;;
    three)     bindings bochsfb 3; bindings screenmap 3; result 7 ;;
    nommio)    bindings bochsfb 0; bindings screenmap 0; result 1
               want "^bochs: no framebuffer or no register BAR " "reason for the refusal" ;;
  esac
}
