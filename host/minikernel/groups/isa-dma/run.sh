# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The floppy controller is the PC's own. Without the format, QEMU would
# refuse writes to sector 0.
DEV="-drive if=floppy,index=0,format=raw,file=floppy.img"
DEV="$DEV -audiodev wav,id=wav,path=sound.wav"
DEV="$DEV -device sb16,audiodev=wav,iobase=0x220,irq=5,dma=1,dma16=5"
DRIVE=drive.py
# test.c then declares channel 3, but the controller asks for channel 2.
[ "$VARIANT" != wrongdma ] || GUEST_FAILS=1

prepare() {
  pattern 3 1474560 > "$RUN/floppy.img"
  { pattern 4 4608; tail -c +4609 "$RUN/floppy.img"; } > "$RUN/written.img"
}

verify() {
  bindings isaprobe 3
  bindings giomap 3
  if [ "$VARIANT" = wrongdma ]; then
    want "^probe 0700: no interrupt\$" "timeout in the driver"
    want "^FAIL: isa floppy read: status " "report of the missing data"
    result 3
    return
  fi
  want "^isa 5043:0700 reg0 io 3f0\+6 irq 6 dma 2\$" "declaration of the floppy controller"
  want "^isa 5043:b003 reg0 io 220\+10 irq 5 dma 1 dma 5\$" "declaration of the sound card"
  want "^isa 5043:0900 reg0 mem b8000\+8000\$" "declaration of the text window"
  cmp "$RUN/floppy.img" "$RUN/written.img" || fail "the floppy image is not as written"
  python3 -I "$G/wave.py" "$RUN/sound.wav" 5 40000 || fail "the sound is not as written"
  result 8
}
