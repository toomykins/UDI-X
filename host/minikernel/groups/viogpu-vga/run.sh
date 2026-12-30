# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# -vga none stops QEMU from adding a display of its own.
DEV="-vga none -device virtio-vga,id=gpu,addr=10"
DRIVE=drive.py
case $VARIANT in
  # Other places for the virtio structures, a second output, and no firmware.
  layout) DEV="$DEV,romfile=,page-per-vq=on,max_outputs=2,hostmem=16M"
          [ "$ARCH" != x86_64 ] || MACHINE=q35 ;;
  # The device refuses to allocate a picture of 1200 KiB.
  nomem)  DEV="$DEV,max_hostmem=1M" ;;
esac

verify() {
  bindings viogpu 1
  bindings screenmap 1
  case $VARIANT in
    nomem)  result 3
            want "^viogpu: command 0x101: error 0x1201\$" "refusal by the device" ;;
    silent) result 3
            count "^viogpu: no answer to command 0x" 1 "timeout" ;;
    *)      result 8
            want "^viogpu: released \([1-9][0-9]* commands, 0 errors\)\$" "clean release" ;;
  esac
}
