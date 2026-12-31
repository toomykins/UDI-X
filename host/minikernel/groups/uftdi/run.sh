# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# usb-serial is plugged in when drive.py connects to "line", usb-braille is
# added later on "dots". QEMU logs what its FTDI model is told in usb.log.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
case $VARIANT in
  uhci) HC=piix3-usb-uhci BOUND=udi_uhci ;;
  ohci) HC=pci-ohci BOUND=udi_ohci ;;
  *) HC=qemu-xhci BOUND=udi_xhci ;;
esac
DEV="-device $HC,id=usb,bus=$BUS,addr=4"
DEV="$DEV -chardev socket,id=line,path=line,server=on,wait=off"
DEV="$DEV -device usb-serial,id=serial,bus=usb.0,chardev=line"
DEV="$DEV -chardev socket,id=dots,path=dots,server=on,wait=off"
DEV="$DEV -D usb.log -trace events=events"
DRIVE=drive.py
[ "$VARIANT" != badbyte ] || GUEST_FAILS=1

prepare() { echo 'usb_serial_*' > "$RUN/events"; }

verify() {
  bindings "$BOUND" 1
  bindings udi_uftdi 1
  bindings serialmap 1
  if [ "$VARIANT" = badbyte ]; then
    result 1
    want "^FAIL: uftdi: byte 1000 from the host is " "report of the wrong byte"
    return
  fi
  result 19
  reject "^uftdi: (bind failed|cannot open)" "driver error"
  if [ "$VARIANT" = uhci ]; then
    # A UHCI has no news of the unplugging before udi_usbd looks at the port:
    # the transfers fail first.
    count "^uftdi: (device gone|too many errors, giving up)\$" 1 "unplug reports"
  else
    reject "^uftdi: (bulk|too many)" "driver error"
    count "^uftdi: device gone\$" 1 "unplug reports"
  fi
}
