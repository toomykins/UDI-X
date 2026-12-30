# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Each device is on a root port. The PenPartner is a full-speed device, which
# EHCI cannot serve, so that boot has an OHCI controller for it.
DRIVE=drive.py
case $VARIANT in
  ohci) HC="pci-ohci,num-ports=4" VERSION=,usb_version=1 SPEED=full ;;
  ehci) HC=ich9-usb-ehci1 VERSION= SPEED=high ;;
  *) HC=qemu-xhci VERSION= SPEED=high ;;
esac
DEV="-device $HC,id=hc"
PEN=hc.0
[ "$VARIANT" != ehci ] || { DEV="$DEV -device pci-ohci,num-ports=4,id=fs"; PEN=fs.0; }
DEV="$DEV -device usb-kbd,bus=hc.0,port=1,id=kbd$VERSION"
DEV="$DEV -device usb-mouse,bus=hc.0,port=2,id=mouse$VERSION"
DEV="$DEV -device usb-tablet,bus=hc.0,port=3,id=tablet$VERSION"
DEV="$DEV -device usb-wacom-tablet,bus=$PEN,port=4,id=pen"
[ "$VARIANT" != wrong ] || GUEST_FAILS=1

verify() {
  bindings udi_uhid 4
  bindings inputmap 4
  boots=2
  if [ "$VARIANT" = wrong ]; then
    boots=1
    result 1
    want "^FAIL: tablet: one unit off: unexpected event: " "report of the wrong position"
  else
    result 41
    want "^PASS: [1-9][0-9]* interrupts during input\$" "interrupts"
    want "^PASS: 4 devices unbound while they were polled\$" "unbind"
  fi
  # How the driver took each device, at the start and after the plugging.
  for how in "boot keyboard 0627:0001" "report mouse 0627:0001" \
             "report tablet 0627:0001" "vendor pen tablet 056a:0000"; do
    count "^uhid: $how interface 0, " $boots "times \"$how\""
  done
  count "^usbd: port [0-9]+: $SPEED speed device 0627:0001 " $((3 * boots)) "$SPEED-speed devices"
  reject "^uhid: .*(failed|dropped)" "trouble in the driver"
}
