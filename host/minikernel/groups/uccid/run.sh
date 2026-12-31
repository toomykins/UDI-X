# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The reader's card is ccid-card-passthru, and drive.py is the card behind its
# socket "card". A second reader is plugged in later, with the socket "card2".
# In the "emulated" boot the card is ccid-card-emulated, with a key made here.
# QEMU records the readers' USB packets in usb.pcap and usb2.pcap.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
case $VARIANT in
  uhci) HC=piix3-usb-uhci BOUND=udi_uhci ;;
  ohci) HC=pci-ohci BOUND=udi_ohci ;;
  *) HC=qemu-xhci BOUND=udi_xhci ;;
esac
DEV="-device $HC,id=usb,bus=$BUS,addr=4 -device usb-ccid,id=reader,bus=usb.0,pcap=usb.pcap"
if [ "$VARIANT" = emulated ]; then
  DEV="$DEV -device ccid-card-emulated,id=card,bus=reader.0,backend=certificates"
  # QEMU runs in $RUN. Its buffer for these names is short.
  DEV="$DEV,db=sql:nss,cert1=cert1,cert2=cert1,cert3=cert1"
else
  DEV="$DEV -chardev socket,id=card,path=card,server=on,wait=off"
  DEV="$DEV -chardev socket,id=card2,path=card2,server=on,wait=off"
  DEV="$DEV -device ccid-card-passthru,bus=reader.0,chardev=card"
fi
DRIVE=drive.py
[ "$VARIANT" != badbyte ] || GUEST_FAILS=1

prepare() {
  [ "$VARIANT" != emulated ] || python3 -I "$G/nssdb.py" "$RUN/nss"
}

verify() {
  bindings "$BOUND" 1
  bindings udi_uccid 1
  bindings giomap 1
  reject "^uccid: bind failed" "driver error"
  case $VARIANT in
    badbyte)
      result 3
      want "^FAIL: uccid: byte 1000 from the card is " "report of the wrong byte"
      return ;;
    emulated)
      result 6
      reject "^uccid: (bulk|interrupt|too many|the reader has)" "driver error"
      return ;;
    uhci)
      # A UHCI has no news of the unplugging before udi_usbd looks at the port:
      # the transfers fail first.
      count "^uccid: (the reader has gone|too many errors, giving up)\$" 1 "unplug reports" ;;
    *)
      reject "^uccid: (bulk|interrupt|too many)" "driver error"
      count "^uccid: the reader has gone\$" 1 "unplug reports" ;;
  esac
  result 14
  # after three timeouts, at the unbind, and see bye() in drive.py
  case $VARIANT in uhci|ohci) aborts=5 ;; *) aborts=4 ;; esac
  count "^uccid: the reader did not abort a command\$" $aborts "refused aborts"
}
