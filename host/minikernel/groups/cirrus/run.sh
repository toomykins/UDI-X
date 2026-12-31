# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# -vga none keeps QEMU from adding an adapter of its own.
CARD="-device cirrus-vga,id=screen,addr=10"
DRIVE=drive.py
case $VARIANT in
  # late.c delays the driver's register scripts in "deferred".
  ""|deferred) DEV="$CARD" ;;
  leftover) DEV="$CARD,vgamem_mb=8" ;;
  bare)     DEV="$CARD,vgamem_mb=16,blitter=off,romfile=" ;;
  # The guest takes the register BAR away.
  nobar)    DEV="$CARD" DRIVE= ;;
  # QEMU 8.2 sets up only the first card as a GD5446.
  second)   DEV="$CARD -device cirrus-vga,id=other,addr=11" DRIVE= ;;
esac
DEV="-vga none $DEV"

verify() {
  case $VARIANT in
    nobar)
      bindings udi_cirrus 0
      bindings cirrusclient 0
      want "^udi_cirrus: BARs [1-9a-f][0-9a-f]* and 00000000\$" "refusal without registers"
      result 1
      return ;;
    second)
      want "^udi_cirrus: part ID 00 is not a GD5446\$" "refusal of the second card"
      reject "^udi: bound udi_cirrus .* 00:11\.0" "driver on the second card"
      result 1
      return ;;
  esac
  bindings udi_cirrus 1
  bindings cirrusclient 1
  want "^udi_cirrus: GD5446 revision 0, 4096 KiB, 6 modes\$" "description of the chip"
  # One check more where the driver finds the VGA BIOS's text screen, or what
  # the guest left in the registers.
  case $ARCH-$VARIANT in
    x86_64-|*-leftover) result 14 ;;
    *) result 13 ;;
  esac
}
