# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The device exports $RUN/files, which prepare() makes and drive.py compares
# with what the guest did. QEMU records the USB packets in usb.pcap. A second
# device, plugged in later, exports $RUN/other.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
case $VARIANT in
  ehci) HC=ich9-usb-ehci1 BOUND=udi_ehci ;;
  uhci) HC=piix3-usb-uhci BOUND=udi_uhci ;;
  ohci) HC=pci-ohci BOUND=udi_ohci ;;
  slow) HC=piix3-usb-uhci,bandwidth=64 BOUND=udi_uhci ;;	# one packet per ms
  *) HC=qemu-xhci BOUND=udi_xhci ;;
esac
case $VARIANT in readonly) RO=on ;; *) RO=off ;; esac
DEV="-device $HC,id=usb,bus=$BUS,addr=4"
DEV="$DEV -device usb-mtp,id=mtp,bus=usb.0,rootdir=$RUN/files,readonly=$RO,pcap=usb.pcap"
DRIVE=drive.py
ONCE='^umtp: the controller asks for events only once$'
[ "$VARIANT" != badfile ] || GUEST_FAILS=1

# file <name> <seed> <bytes>: the names, seeds and sizes are also in test.c.
file() {
  pattern "$2" "$3" > "$RUN/files/$1"
  touch -d 2026-01-02T03:04:05Z "$RUN/files/$1"
}

prepare() {
  mkdir -p "$RUN/files/sub" "$RUN/other"
  file empty.bin 1 0
  file tiny.bin 2 1
  file packet.bin 3 500		# 512 bytes with the header
  file pages.bin 4 8180		# 8192
  file large.bin 5 300001
  file sub/nested.bin 6 4097
  if [ "$VARIANT" = badfile ]; then
    printf '\377' | dd of="$RUN/files/large.bin" bs=1 seek=299999 conv=notrunc 2>/dev/null
    touch -d 2026-01-02T03:04:05Z "$RUN/files/large.bin"
  fi
  touch "$RUN/files/.hidden"	# QEMU does not show it
  pattern 7 300001 > "$RUN/other/again.bin"
  touch -d 2026-01-02T03:04:05Z "$RUN/other/again.bin"
  cp -a "$RUN/files" "$RUN/before"
}

verify() {
  bindings "$BOUND" 1
  bindings udi_umtp 1
  bindings giomap 1
  # QEMU's xHCI model is the only one that does not ask again.
  case $BOUND in
    udi_xhci) want "$ONCE" "report of a controller that asks only once" ;;
    *) reject "$ONCE" "replacement of interrupt transfers" ;;
  esac
  reject "^umtp: (bind failed|too many|the device refuses)" "driver complaint"
  case $VARIANT in
    badfile)
      result 2
      want "^FAIL: umtp: large.bin: byte 299999 is ff, not " "report of the wrong byte" ;;
    slow)
      result 3
      # More than one if a command timed out too. The capture tells them apart.
      want "^umtp: bulk out failed \(usb result 2\)\$" "timeout of data for the device"
      want "^umtp: bulk in failed \(usb result 2\)\$" "timeout of data from it" ;;
    readonly)
      result 4
      diff -r "$RUN/before" "$RUN/files" || fail "the guest changed a file" ;;
    *)
      result 16
      count "^umtp: the device (has gone|does not answer any more)\$" 1 "unplug reports"
      count "^umtp: released, session closed\$" 3 "sessions closed at an unbind" ;;
  esac
}
