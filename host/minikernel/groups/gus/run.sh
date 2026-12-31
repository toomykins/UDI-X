# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# No host sound device is opened: QEMU plays into a WAV file.
# One clock for guest and sound card, or a pause of the host would drain the
# ring while the guest cannot fill it.
OPTIONS="$OPTIONS -icount shift=3,sleep=off"
WAV=$RUN/gus.wav
DEV="-audiodev wav,id=snd,path=$WAV,out.frequency=44100,out.channels=2,out.format=s16"
case $VARIANT in
  "") DEV="$DEV -device gus,audiodev=snd" ;;
  # The driver has to take the resources from the bus.
  moved) DEV="$DEV -device gus,audiodev=snd,iobase=0x260,irq=5,dma=1" ;;
  # test.c declares channel 3, but the card asks for channel 1.
  wrongdma) DEV="$DEV -device gus,audiodev=snd,dma=1" GUEST_FAILS=1 ;;
  absent) DEV= ;;
esac

wave() {
  python3 -I "$G/wave_check.py" "$WAV" "$@"
}

verify() {
  if [ "$VARIANT" = absent ]; then
    bindings udi_gus 0
    want "^udi_gus: no GF1 with memory\$" "report of the missing card"
    want "^udi_gus: bind failed: the card was refused\$" "refusal"
    result 1
    return
  fi
  bindings udi_gus 1
  bindings audiomap 1
  case $VARIANT in
    wrongdma)
      want "^udi_gus: the DMA channel stands still\$" "report of the DMA channel"
      want "^FAIL: gus: stream request 1: status 6\$" "refusal to start"
      result 2
      return ;;
    moved)
      want "^isa 5043:4746 reg0 io 260\+10 reg1 io 360\+8 irq 5 dma 1\$" "declaration of the card"
      want "^udi_gus: UltraSound, IRQ 5, DMA 1\$" "report of the card"
      wave moved || fail "the WAV file is not what the guest played"
      reject "^udi_gus: (the|bad|no|bind)" "trouble report"
      result 10 ;;
    *)
      want "^isa 5043:4746 reg0 io 240\+10 reg1 io 340\+8 irq 7 dma 3\$" "declaration of the card"
      want "^udi_gus: UltraSound, IRQ 7, DMA 3\$" "report of the card"
      count "^PASS: gus play .* [1-9][0-9]* interrupts" 17 "segments with interrupts"
      count "^udi_gus: no interrupts, polling\$" 1 "report of the missing interrupts"
      count "^udi_gus: the card stands still\$" 1 "report of the stopped voice"
      count "^udi_gus: the position is not in the ring\$" 1 "report of the moved voice"
      result 31
      wave plain || fail "the WAV file is not what the guest played"
      # The comparison must notice one wrong sample, and one frame too few.
      for fault in sample frame; do
        wave plain "$fault" > "$RUN/$fault.txt" 2>&1 && fail "wave_check.py misses a wrong $fault"
        grep "^wave: S16 stereo: frame" "$RUN/$fault.txt" || fail "no complaint about a wrong $fault"
      done ;;
  esac
  want "^udi_gus: unbound after [1-9][0-9]* interrupts\$" "driver unbind"
}
