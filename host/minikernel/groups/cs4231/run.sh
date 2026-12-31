# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# No host sound device is opened: QEMU plays into a WAV file.
# One clock for guest and sound card, or a pause of the host would drain the
# ring while the guest cannot fill it.
OPTIONS="$OPTIONS -icount shift=3,sleep=off"
WAV=$RUN/cs4231.wav
DEV="-audiodev wav,id=snd,path=$WAV,out.frequency=44100,out.channels=2,out.format=s16"
# The codec's usual line is 9, which the PC's ACPI device has too. An edge of
# an ISA card and a level of PCI cannot share it, so there is no ACPI here.
MACHINE=pc,acpi=off
case $VARIANT in
  "") DEV="$DEV -device cs4231a,audiodev=snd" ;;
  # The driver has to take the resources from the bus.
  moved) MACHINE=pc DEV="$DEV -device cs4231a,audiodev=snd,iobase=0xe84,irq=7,dma=1" ;;
  # test.c declares channel 3, but the codec asks for channel 1.
  wrongdma) DEV="$DEV -device cs4231a,audiodev=snd,dma=1" GUEST_FAILS=1 ;;
  absent) DEV= ;;
esac

wave() {
  python3 -I "$G/wave_check.py" "$WAV" "$@"
}

verify() {
  if [ "$VARIANT" = absent ]; then
    bindings udi_cs4231 0
    want "^udi_cs4231: no CS4231, ID 0\$" "report of the ID"
    want "^udi_cs4231: bind failed: the card was refused\$" "refusal"
    result 1
    return
  fi
  bindings udi_cs4231 1
  bindings audiomap 1
  case $VARIANT in
    wrongdma)
      want "^udi_cs4231: the card stands still\$" "report of the DMA channel"
      want "^FAIL: cs4231: buffer 0: tag 0 status 6, " "report of the first buffer"
      result 2
      return ;;
    moved)
      want "^isa 5043:b007 reg0 io e84\+4 irq 7 dma 1\$" "declaration of the card"
      want "^udi_cs4231: CS4231A, version a0, IRQ 7, DMA 1\$" "report of the card"
      wave moved || fail "the WAV file is not what the guest played"
      reject "^udi_cs4231: (the|bad|no|bind)" "trouble report"
      result 11 ;;
    *)
      want "^isa 5043:b007 reg0 io 534\+4 irq 9 dma 3\$" "declaration of the card"
      want "^udi_cs4231: CS4231A, version a0, IRQ 9, DMA 3\$" "report of the card"
      count "^PASS: cs4231 play .* [1-9][0-9]* interrupts" 16 "segments with interrupts"
      count "^udi_cs4231: no interrupts, polling\$" 1 "report of the missing interrupts"
      count "^udi_cs4231: the card stands still\$" 1 "report of the stopped codec"
      count "^udi_cs4231: the position is not in the ring\$" 1 "report of the bad count"
      result 29
      wave plain || fail "the WAV file is not what the guest played"
      # The comparison must notice one wrong sample, and one frame too few.
      for fault in sample frame; do
        wave plain "$fault" > "$RUN/$fault.txt" 2>&1 && fail "wave_check.py misses a wrong $fault"
        grep "^wave: S16 stereo: frame" "$RUN/$fault.txt" || fail "no complaint about a wrong $fault"
      done ;;
  esac
  want "^udi_cs4231: unbound after [1-9][0-9]* interrupts\$" "driver unbind"
}
