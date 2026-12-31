# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# No host sound device is opened: QEMU plays into a WAV file.
# One clock for guest and sound card, or a pause of the host would drain the
# ring while the guest cannot fill it.
OPTIONS="$OPTIONS -icount shift=3,sleep=off"
WAV=$RUN/sb16.wav
DEV="-audiodev wav,id=snd,path=$WAV,out.frequency=44100,out.channels=2,out.format=s16"
case $VARIANT in
  "") DEV="$DEV -device sb16,audiodev=snd" ;;
  # The driver has to take the resources from the bus.
  moved) DEV="$DEV -device sb16,audiodev=snd,iobase=0x240,irq=7,dma=3,dma16=7,version=0x040d" ;;
  # test.c declares channel 5, but the card asks for channel 6.
  wrongdma) DEV="$DEV -device sb16,audiodev=snd,dma16=6" GUEST_FAILS=1 ;;
  olddsp) DEV="$DEV -device sb16,audiodev=snd,version=0x0302" ;;	# a Sound Blaster Pro
  absent) DEV= ;;
esac

wave() {
  python3 -I "$G/wave_check.py" "$WAV" "$@"
}

verify() {
  case $VARIANT in olddsp|absent)
    bindings udi_sb16 0
    [ "$VARIANT" = absent ] && VERSION="0\.00" || VERSION="3\.02"
    want "^udi_sb16: DSP version $VERSION\$" "report of the version"
    want "^udi_sb16: bind failed: no Sound Blaster 16\$" "refusal"
    result 1
    return ;;
  esac
  bindings udi_sb16 1
  bindings audiomap 1
  case $VARIANT in
    wrongdma)
      want "^udi_sb16: the DMA channel stands still\$" "report of the DMA channel"
      want "^FAIL: sb16: buffer 0: tag 0 status 6, " "report of the first buffer"
      result 2
      return ;;
    moved)
      want "^isa 5043:b003 reg0 io 240\+10 irq 7 dma 3 dma 7\$" "declaration of the card"
      want "^udi_sb16: DSP 4\.13, IRQ 7, DMA 3 and 7\$" "report of the card"
      wave moved || fail "the WAV file is not what the guest played"
      reject "^udi_sb16: (the|bad|no|bind)" "trouble report"
      result 5 ;;
    *)
      want "^isa 5043:b003 reg0 io 220\+10 irq 5 dma 1 dma 5\$" "declaration of the card"
      want "^udi_sb16: DSP 4\.05, IRQ 5, DMA 1 and 5\$" "report of the card"
      count "^PASS: sb16 play .* [1-9][0-9]* interrupts" 11 "segments with interrupts"
      count "^udi_sb16: no interrupts, polling\$" 1 "report of the missing interrupts"
      count "^udi_sb16: the DMA channel stands still\$" 1 "report of the reset DSP"
      count "^udi_sb16: bad DMA count, " 1 "report of the bad count"
      result 24
      wave plain || fail "the WAV file is not what the guest played"
      # The comparison must notice one wrong sample, and one frame too few.
      for fault in sample frame; do
        wave plain "$fault" > "$RUN/$fault.txt" 2>&1 && fail "wave_check.py misses a wrong $fault"
        grep "^wave: S16 stereo: frame" "$RUN/$fault.txt" || fail "no complaint about a wrong $fault"
      done ;;
  esac
  want "^udi_sb16: unbound after [1-9][0-9]* interrupts\$" "driver unbind"
}
