# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# -vga none keeps QEMU from adding an adapter of its own.
SMALL="id=screen,addr=10,ram_size_mb=16,vgamem_mb=8"
CARD="-device qxl-vga,$SMALL"
DRIVE=drive.py
case $VARIANT in
  ""|leftover) DEV="$CARD" ;;
  secondary) DEV="-device qxl,id=screen,addr=10" MACHINE=q35 ;;
  rev3)      DEV="$CARD,revision=3" ;;
  rev4)      DEV="$CARD,revision=4" ;;
  # Both are on the same interrupt line.
  two)       DEV="$CARD -device qxl,id=other,addr=14,ram_size_mb=16,vgamem_mb=8" ;;
  hang)      DEV="$CARD" ;;
  # The only listener is the Unix socket in $RUN. The server passes on the size
  # of the client's window only if there is an agent port, used or not.
  spice)     DEV="$CARD,xres=1234,yres=500 -spice unix=on,addr=spice,disable-ticketing=on\
,image-compression=off,jpeg-wan-compression=never,zlib-glz-wan-compression=never\
,streaming-video=off,agent-mouse=off\
 -chardev spicevmc,id=agent,name=vdagent -device isa-serial,chardev=agent,index=2" ;;
  old)       DEV="$CARD,revision=2" DRIVE= ;;
  # The guest takes the I/O BAR away.
  noports)   DEV="$CARD" DRIVE= ;;
  # The guest pretends that no interrupt line is connected.
  noirq)     DEV="$CARD" DRIVE= ;;
esac
DEV="-vga none $DEV"

refused() {
  bindings udi_qxl 0
  bindings qxlclient 0
  want "^udi_qxl: $1\$" "refusal"
  result 1
}

verify() {
  case $VARIANT in
    old)     refused "the revision is too old"; return ;;
    noports) refused "a BAR has no address"; return ;;
    noirq)   refused "no interrupt"; return ;;
    two)     bindings udi_qxl 2; bindings qxlclient 2 ;;
    *)       bindings udi_qxl 1; bindings qxlclient 1 ;;
  esac
  # With a remote client, the masked flush of the last check can wait for a
  # released command first. The driver then turns the interrupts on again.
  [ "$VARIANT" = spice ] && missed='[0-9]+' || missed='[1-9][0-9]*'
  want "^udi_qxl: unbound after [1-9][0-9]* interrupts, $missed missed\$" "interrupts"
  case $VARIANT in
    spice)              result 10 ;;
    hang)               result 4 ;;
    leftover|secondary) result 17 ;;
    *)                  result 18 ;;
  esac
}
