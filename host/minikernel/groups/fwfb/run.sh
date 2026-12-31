# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# -vga none stops QEMU from adding a display of its own.
DEV="-vga none -device bochs-display,id=fb"
DRIVE=drive.py
FIRMWARE= MODE=
[ "$ARCH" != x86_64 ] || MACHINE=q35
case $VARIANT in
  "") DEV="$DEV -device ramfb,id=ramfb" ;;
  fault) GUEST_FAILS=1 ;;
  uefi) FIRMWARE=uefi MODE=1024x768x32
    # AAVMF draws on ramfb, but not on bochs-display. acpi=off: it hands over the device tree.
    [ "$ARCH" != arm64 ] || DEV="-vga none -device ramfb,id=fb" MACHINE="$MACHINE,acpi=off" ;;
  uefi-800) FIRMWARE=uefi MODE=800x600x32 ;;
  # This picture is in RAM, which the memory map has as reserved.
  uefi-ramfb) FIRMWARE=uefi MODE=800x600x32 DEV="-vga none -device ramfb,id=fb" ;;
  # bochs-display is no VGA, and the BIOS needs one.
  bios24) FIRMWARE=bios MODE=1280x1024x24 DEV="-vga none -device VGA,id=fb" ;;
  bios16) FIRMWARE=bios MODE=1024x768x16 DEV="-vga none -device VGA,id=fb" ;;
  # As on a PC: a USB drive to start from and a disk that is not ours, both writable
  usb) FIRMWARE=usb SUCCESS=0
    DEV="$DEV -drive if=none,id=other,format=raw,file=disk1.img"
    DEV="$DEV -device virtio-blk-pci,drive=other" ;;
esac

# The machine's own firmware and its variables are never touched: QEMU gets the
# packages' files, and a copy of the empty variables to write to.
OVMF=${OVMF:-/usr/share/OVMF}
AAVMF=${AAVMF:-/usr/share/AAVMF}
pflash() {
  [ -f "$1" ] && [ -f "$2" ] || die "no $1 or $2: install $3"
  cp --sparse=always "$2" "$RUN/vars.fd"
  chmod u+w "$RUN/vars.fd"
  BOOT="-drive if=pflash,format=raw,unit=0,readonly=on,file=$1"
  BOOT="$BOOT -drive if=pflash,format=raw,unit=1,file=vars.fd"
}

prepare() {
  case $FIRMWARE:$ARCH in
    uefi:arm64) pflash "$AAVMF/AAVMF_CODE.fd" "$AAVMF/AAVMF_VARS.fd" qemu-efi-aarch64
      python3 -I "$HERE/uefi_image.py" efi "$IMAGE" "$RUN/boot.img" ;;
    uefi:*) pflash "$OVMF/OVMF_CODE_4M.fd" "$OVMF/OVMF_VARS_4M.fd" ovmf
      python3 -I "$HERE/uefi_image.py" grub "$IMAGE" "$RUN/boot.img" $MODE ;;
    bios:*) python3 -I "$HERE/uefi_image.py" bios "$IMAGE" "$RUN/boot.img" $MODE ;;
    usb:*) pflash "$OVMF/OVMF_CODE_4M.fd" "$OVMF/OVMF_VARS_4M.fd" ovmf
      # make check-fwfb-usb tests the very image that make fwfb-usb has built.
      if [ -n "${FWFB_IMAGE:-}" ]; then
        cp --sparse=always "$FWFB_IMAGE" "$RUN/boot.img"
      else
        python3 -I "$HERE/uefi_image.py" grub "$IMAGE" "$RUN/boot.img" auto \
          group=fwfb variant=usb
      fi
      disk 1
      keep "$RUN/boot.img"
      keep "$RUN/disk1.img" ;;
    *) return 0 ;;
  esac
  if [ $FIRMWARE = usb ]; then
    BOOT="$BOOT -drive if=none,id=boot,format=raw,file=boot.img -device qemu-xhci"
    BOOT="$BOOT -device usb-storage,drive=boot,bootindex=0"
    return
  fi
  BOOT="$BOOT -drive if=none,id=boot,format=raw,readonly=on,file=boot.img"
  BOOT="$BOOT -device virtio-blk-pci,drive=boot,bootindex=0"
}

# Each damaged description is announced with the report that the driver must give next.
reports() {
  awk -v n="$1" '
    /^DAMAGED: / { if (want != "") bad++; sub(/.*: /, ""); want = $0; next }
    /^udi_fwfb: refused: / { sub(/^udi_fwfb: refused: /, "")
      if (want != "" && $0 == want) good++; else bad++
      want = "" }
    END { exit !(good == n && !bad && want == "") }' "$RUN/log" ||
    fail "not every damaged description got its report"
}

verify() {
  if [ "$VARIANT" = usb ]; then
    result 5
    reject "^pci " "look at the PCI devices"
    unchanged "$RUN/boot.img"
    unchanged "$RUN/disk1.img"
    return
  fi
  bindings plat_map 1
  bindings udi_fwfb 1
  bindings screenmap 1
  case $VARIANT in
    "") result 20
        reports 49
        count "^udi_fwfb: refused: " 49 "refusals"
        want "^udi_fwfb: unbound after [0-9]+ flushes, 1 stopped\$" "flush stopped by the handover"
        count "^screenmap: the driver has lost the mode\$" 1 "events after a resume" ;;
    fault) result 2
        want "^FAIL: fb: 608 lines .* words outside the picture have changed" "damage to the guard area" ;;
    *) result 8
        reject "^udi_fwfb: refused: " "refusal"
        want "^udi_fwfb: unbound after [0-9]+ flushes, 1 stopped\$" "flush stopped by the handover"
        count "^screenmap: the driver has lost the mode\$" 1 "events after a resume" ;;
  esac
  case $VARIANT:$ARCH in
    uefi:arm64|uefi-ramfb:*) ;;		# nothing takes over from ramfb here
    *) want "^bochs: 1234:1111 " "native driver" ;;
  esac
  reject "memory lost" "loss of memory"
}
