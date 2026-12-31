# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# -vga none stops QEMU from adding a display of its own. In the bare boot the
# device has no VGA BIOS and little memory.
DEV="-vga none -device vmware-svga,id=svga,addr=10"
DRIVE=drive.py
if [ "$VARIANT" = bare ]; then
  DEV="$DEV,romfile=,vgamem_mb=2"
  MACHINE=q35
elif [ "$VARIANT" = tiny ]; then
  DEV="$DEV,vgamem_mb=1"
fi

verify() {
  if [ "$VARIANT" = tiny ]; then
    bindings udi_vmsvga 0
    bindings svgaclient 0
    want "^vmsvga: no mode fits, or no usable FIFO\$" "refusal by the driver"
  else
    bindings udi_vmsvga 1
    bindings svgaclient 1
  fi
  case $VARIANT in
    "")      result 11 ;;
    bare)    result 9 ;;
    tiny)    result 1 ;;
    stalled) result 4
             want "^vmsvga: the FIFO stays full\$" "report of the stalled device" ;;
  esac
  want "^vmsvga: capabilities [0-9a-f]{8}, [0-9]+ KiB of video memory, " "probe of the device"
}
