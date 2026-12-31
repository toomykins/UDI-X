# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# -vga none stops QEMU from adding a display of its own. On x86-64 QEMU loads
# the VGA BIOS for ramfb by itself, and SeaBIOS shows its text with it.
DEV="-vga none -device ramfb,id=ramfb"
DRIVE=drive.py
[ "$ARCH" != x86_64 ] || MACHINE=q35
case $VARIANT in
  absent) DEV="-vga none" DRIVE= ;;
  # Files of the same name that are not the device's. QEMU lets no guest write
  # to these.
  size) DEV="-vga none -fw_cfg name=etc/ramfb,file=file.bin" DRIVE= SIZE=27 ;;
  readonly) DEV="-vga none -fw_cfg name=etc/ramfb,file=file.bin" DRIVE= SIZE=28 ;;
esac

prepare() {
  [ -z "${SIZE:-}" ] || truncate -s "$SIZE" "$RUN/file.bin"
}

verify() {
  bindings udi_fwcfg 1
  case $VARIANT in
    absent|size)
      bindings udi_ramfb 0
      bindings screenmap 0
      result 1 ;;
    *)
      bindings udi_ramfb 1
      bindings screenmap 1 ;;
  esac
  case $VARIANT in
    "") result 19
        count "^udi_ramfb: unbound after [1-9][0-9]* writes and [1-9][0-9]* flushes\$" 5 "reports at the end"
        reject "^udi_ramfb: (fw_cfg refused|the screen may show)" "failed write" ;;
    absent) want "^udi_ramfb: bind failed: there is no etc/ramfb\$" "reason for the refusal" ;;
    size) want "^udi_ramfb: bind failed: etc/ramfb has the wrong size\$" "reason for the refusal" ;;
    readonly) result 3
        # Nothing was written, so nothing has to be taken back.
        count "^udi_ramfb: fw_cfg refused with status " 2 "failed writes"
        reject "^udi_ramfb: the screen may show" "warning at the end" ;;
  esac
  reject "memory lost" "loss of memory"
}
