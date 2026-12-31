# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Both boards have two banks. The second gets an image. With an image in the
# first the board would start from it, so that one is without, and drive.py
# looks at it as memory.
S=262144				# erase block
case $ARCH in arm64) MIB=64 BASE=0x0 ;; *) MIB=32 BASE=0x20000000 ;; esac
DEV="-drive if=pflash,unit=1,format=raw,file=flash.img"
[ "$VARIANT" != readonly ] || DEV="$DEV,readonly=on"
DRIVE=drive.py

# put FILE OFFSET < data
put() { dd of="$1" bs=512 seek=$(($2 / 512)) conv=notrunc status=none; }
ones() { head -c "$1" /dev/zero | tr '\0' '\377'; }

prepare() {
  echo $((BASE)) > "$RUN/base"
  I=$RUN/flash.img
  truncate -s ${MIB}M "$I"
  pattern 1 $S | put "$I" 0
  pattern 2 $S | put "$I" $S
  ones $S | put "$I" $((2 * S))
  pattern 3 $S | put "$I" $((3 * S))
  pattern 4 4096 | put "$I" $((MIB * 1048576 - 4096))
  W=$RUN/written.img
  cp --sparse=always "$I" "$W"
  [ "$VARIANT" != readonly ] || return 0
  # What test.c does
  pattern 10 32768 | put "$W" $((2 * S + 8192))
  pattern 11 65536 | put "$W" $((S - 32768))
  head -c 16384 /dev/zero | put "$W" $((S + 102400))
  ones $S | put "$W" $((3 * S))
  pattern 12 307200 | put "$W" $((5 * S + 51200))
  pattern 13 512 | put "$W" $((MIB * 1048576 - 512))
}

verify() {
  count "^plat " 1 "devices on the platform bus"
  want "^plat flash@[0-9a-f]+ cfi-flash reg0 .* reg1 " "flash with two register sets from the device tree"
  bindings cfiflash 1
  bindings blkmap 2
  bindings blkpart 0
  count "^udi_cfiflash: bank [01]: $((MIB * 1024)) KiB, 2 x16 in x16 mode, little-endian, command set 1, 1 regions, erase 256 KiB, buffer 2048\$" 2 "banks of two chips"
  cmp "$RUN/flash.img" "$RUN/written.img" || fail "the image is not as expected"
  if [ "$VARIANT" = readonly ]; then result 5; else result 6; fi
}
