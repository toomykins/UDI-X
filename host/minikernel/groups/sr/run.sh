# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# One scsi-cd. The discs are images of tag:block size:blocks as in test.c. Disc
# 3 has more blocks than a CD, so QEMU calls it a DVD. It is sparse.
DRIVE=drive.py

image() {	# <name> <kind> <tag:size:blocks>
  name=$1
  rm -f "${RUN:?}/${name:?}.iso"
  python3 -I "$HERE/sparse_image.py" make "$RUN/$name.iso" "$2" "$3"
}
prepare() {
  image cd1 ata 1:2048:1031
  image cd2 ata 2:2048:1277
  image dvd3 sd 3:2048:400000
  image cd4 ata 4:2048:1500
  if [ "$VARIANT" = badimage ]; then
    # one byte of block 613: the guest has to notice
    printf 'X' | dd of="$RUN/cd1.iso" bs=1 seek=$((613 * 2048 + 1000)) conv=notrunc 2>/dev/null
  fi
  (cd "$RUN" && sha256sum cd1.iso cd2.iso dvd3.iso cd4.iso) > "$RUN/sums"
}

DISC="-drive if=none,id=disc,file=$RUN/cd1.iso,format=raw,readonly=on"
case $VARIANT in
  empty)
    [ "$ARCH" != x86_64 ] || MACHINE=q35
    DEV="-device virtio-scsi-pci,id=scsi -device scsi-cd,id=cd,bus=scsi.0" ;;
  usb|usb-old)
    DEV="-device qemu-xhci,id=xhci -device usb-bot,id=bot,bus=xhci.0"
    DEV="$DEV $DISC -device scsi-cd,id=cd,bus=bot.0,scsi-id=0,lun=0,drive=disc" ;;
  *) DEV="-device virtio-scsi-pci,id=scsi $DISC -device scsi-cd,id=cd,bus=scsi.0,drive=disc" ;;
esac
[ "$VARIANT" != badimage ] || GUEST_FAILS=1 DRIVE=

verify() {
  (cd "$RUN" && sha256sum --quiet -c sums) || fail "a disc image changed"
  bindings udi_sr 1
  bindings cdblk 1
  bindings giomap 1
  case $VARIANT in
    badimage)
      result 1
      want "^FAIL: sr CD 1: wrong contents at block 613\$" "report of the corrupt block" ;;
    empty)
      result 6
      bindings vioscsi 1
      want "^udi_sr: QEMU QEMU CD-ROM 2\.5\+: no disc, gen 1\$" "empty drive in the log" ;;
    usb)
      result 7
      bindings umass 1
      want "^udi_sr: .* 1277 blocks of 2048, profile 0008, gen 2\$" "profile of the new disc"
      reject "^udi_sr: no media events\$" "fallback to unit attentions"
      want "^udi_sr: the drive is gone\$" "loss of the drive" ;;
    usb-old)
      result 6
      bindings umass 1
      want "^udi_sr: no media events\$" "fallback to unit attentions"
      want "^udi_sr: the drive is gone\$" "loss of the drive" ;;
    *)
      result 12
      bindings vioscsi 1
      want "^PASS: sr CD 1: .* [1-9][0-9]* interrupts" "interrupts"
      want "^udi_sr: .* 400000 blocks of 2048, profile 0010, " "DVD profile"
      want "^udi_sr: unbound, [1-9][0-9]* reads, " "driver unbind" ;;
  esac
}
