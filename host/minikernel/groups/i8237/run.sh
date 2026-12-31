# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Three sound cards, so that there is one on each channel but the floppy's.
# Without the format, QEMU would refuse writes to sector 0.
card() {
  echo "-audiodev wav,id=$1,path=$1.wav -device sb16,audiodev=$1,iobase=$2,irq=$3,dma=$4,dma16=$5"
}
DEV="-drive if=floppy,index=0,format=raw,file=floppy.img"
case $VARIANT in
  "") DEV="$DEV $(card a 0x220 5 1 5) $(card b 0x240 7 0 6) $(card c 0x260 10 3 7)"
      DRIVE=drive.py ;;
  words) DEV="$DEV -global isa-fdc.dma=5" ;;	# no PC has this
  absent) DEV= ;;
esac

prepare() {
  pattern 3 1474560 > "$RUN/floppy.img"
  { pattern 4 4608; tail -c +4609 "$RUN/floppy.img"; } > "$RUN/written.img"
}

verify() {
  if [ "$VARIANT" = absent ]; then
    bindings udi_i8237 0
    want "^udi_i8237: bind failed: no DMA controller\$" "refusal"
    result 1
    return
  fi
  bindings udi_i8237 1
  bindings giomap 7
  cmp "$RUN/floppy.img" "$RUN/written.img" || fail "the floppy image is not as written"
  if [ "$VARIANT" = words ]; then
    result 3
    return
  fi
  # The seeds are 10 or 20 and the number of the channel, see test.c.
  for card in a:11:25 b:10:26 c:13:27; do
    python3 -B -I "$G/wave.py" "$RUN/${card%%:*}.wav" $(echo "${card#*:}" | tr : ' ') 8000 ||
      fail "the sound of card ${card%%:*} is not as written"
  done
  result 9
}
