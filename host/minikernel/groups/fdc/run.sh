# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The floppy controller is the PC's own. QEMU takes the type of a drive from
# the size of its image. The sizes and the pattern seeds are also in test.c.
DRIVE=drive.py
FIRST=1474560 SECOND=2949120
[ "$VARIANT" != 5inch ] || { FIRST=1228800 SECOND=368640; }
DEV="-drive if=floppy,index=0,driver=raw,file.driver=blkdebug,file.config=errors"
DEV="$DEV,file.image.driver=file,file.image.filename=a.img"
DEV="$DEV -drive if=floppy,index=1,format=raw,file=b.img,readonly=on"

# put <seed> <first block> <blocks>
put() { pattern "$1" $(($3 * 512)) | dd of="$RUN/want.img" bs=512 seek="$2" conv=notrunc 2>/dev/null; }

prepare() {
  pattern 1 $FIRST > "$RUN/a.img"
  pattern 2 $SECOND > "$RUN/b.img"
  # to change to
  pattern 3 737280 > "$RUN/720k.img"
  pattern 3 184320 > "$RUN/180k.img"
  pattern 4 327680 > "$RUN/320k.img"
  printf '[inject-error]\nevent = "write_aio"\nerrno = "5"\nsector = "2000"\n' > "$RUN/errors"
  cp "$RUN/a.img" "$RUN/want.img"
  case $VARIANT in
  ''|pio)
    put 11 0 1; put 12 17 2; put 13 35 3; put 14 100 128; put 15 2879 1
    put 16 1990 10	# up to the block with the error
    put 16 2001 1
    ;;
  badimage)
    # One wrong byte in block 1700, to show that the guest looks at them all.
    printf '\377' | dd of="$RUN/a.img" bs=1 seek=$((1700 * 512 + 77)) conv=notrunc 2>/dev/null
    cp "$RUN/a.img" "$RUN/want.img"
    GUEST_FAILS=1
    ;;
  esac
  for d in b 720k 180k 320k; do keep "$RUN/$d.img"; done
}

verify() {
  for d in b 720k 180k 320k; do unchanged "$RUN/$d.img"; done
  cmp "$RUN/want.img" "$RUN/a.img" || fail "the first disk is not as written"
  if [ "$VARIANT" = noirq ]; then
    bindings udi_fdc 0
    want "^udi_fdc: no interrupt after a reset" "report of the missing interrupt"
    result 1
    return
  fi
  bindings udi_fdc 1
  bindings fdmap 2
  if [ "$VARIANT" = badimage ]; then
    result 0
    want "^FAIL: fdc drive 0: wrong byte 77 in block 1700\$" "report of the wrong byte"
    return
  fi
  DMA=" dma 2" MODE=DMA CHECKED=0
  # QEMU gives no result for a write without DMA, so the driver reads it back.
  [ "$VARIANT" != pio ] || DMA= MODE="data through the FIFO" CHECKED="[1-9][0-9]*"
  want "^isa 5043:0700 reg0 io 3f0\+6 reg1 io 3f7\+1 irq 6$DMA\$" "declaration of the controller"
  want "^udi_fdc: controller version 90, $MODE\$" "controller in the right mode"
  if [ "$VARIANT" = 5inch ]; then
    result 5
    want "^udi_fdc: unbound: [1-9][0-9]* interrupts, 0 writes checked, 0 retries, 0 errors\$" "unbound driver without errors"
  else
    result 11
    want "^udi_fdc: drive 0: write block [0-9]+ failed: " "report of the write error"
    want "^udi_fdc: unbound: [1-9][0-9]* interrupts, $CHECKED writes checked, 2 retries, 1 errors\$" "unbound driver with one error"
  fi
}
