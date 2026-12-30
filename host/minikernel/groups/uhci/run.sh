# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# A PIIX4 UHCI and the six of an ICH9, these in the functions that they have in
# the chipset, but without the EHCI controllers in front of them (see ehci for
# that). Disk 10+k is on port 1 of controller k. Disk 17 is plugged in later.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
DRIVE=drive.py
DEV="-device piix4-usb-uhci,id=u0,bus=$BUS,addr=4"
k=1
for at in 1d.0 1d.1 1d.2 1a.0 1a.1 1a.2; do
  DEV="$DEV -device ich9-usb-uhci$k,id=u$k,bus=$BUS,addr=$at,multifunction=on"
  k=$((k + 1))
done
for k in 0 1 2 3 4 5 6 7; do
  DEV="$DEV -drive file=$RUN/disk1$k.img,format=raw,if=none,id=d1$k"
  [ "$k" = 7 ] || DEV="$DEV -device usb-storage,id=disk1$k,drive=d1$k,bus=u$k.0,port=1"
done
DEV="$DEV -device usb-kbd,bus=u0.0,port=2 -device usb-mouse,bus=u5.0,port=2 -netdev user,id=n1"
[ "$VARIANT" != badimage ] || GUEST_FAILS=1

prepare() {
  for k in 0 1 2 3 4 5 6 7; do
    disk 1$k 1024
    keep "$RUN/disk1$k.img"
  done
  # One wrong byte on disk 13: the guest has to notice.
  [ "$VARIANT" != badimage ] ||
    printf '!' | dd of="$RUN/disk13.img" bs=1 seek=$((777 * 512 + 300)) conv=notrunc 2>/dev/null
}

verify() {
  bindings udi_uhci 7
  bindings umass 7
  count "^usbd: bound to UHCI, 2 ports\$" 7 "UHCI buses"
  if [ "$VARIANT" = badimage ]; then
    result 4
    want "^FAIL: disk 13: sector 777, byte 300 " "report of the wrong byte"
    return
  fi
  count "^uhid: (keyboard|mouse) .* bound to its input client\$" 2 "HID devices"
  want "^cdce: link up\$" "USB network interface"
  result 15
  # QEMU has no low-speed device.
  want "^uhci: host controller halted" "report of the halted controller"
}
