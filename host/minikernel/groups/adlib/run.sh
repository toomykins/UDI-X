# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# QEMU plays into a WAV file in the format that the card is set to, so nothing
# is resampled. Guest and sound share one clock, or a pause of the host would
# leave a gap. The card is always at 0x388 too.
OPTIONS="$OPTIONS -icount shift=3,sleep=off"
WAV=$RUN/adlib.wav RATE=44100 PORT=388 CARD=
[ "$VARIANT" != moved ] || { RATE=48000 PORT=248 CARD=,iobase=0x240,freq=48000; }
# The audio timer decides when a change is heard. Its usual 10 ms are coarse.
DEV="-audiodev wav,id=snd,timer-period=1000,path=$WAV,out.frequency=$RATE,out.channels=1,out.format=s16"
DEV="$DEV -device adlib,audiodev=snd$CARD"

verify() {
  bindings udi_opl2 1
  bindings giomap 1
  want "^isa 5043:b005 reg0 io $PORT\+2\$" "declaration of the card"
  count "^udi_opl2: FM synthesizer, status 00\$" 1 "synthesizers"
  count "^udi_opl2: bind failed: no OPL2 at this address\$" 1 "refused devices"
  result 8
  python3 -I "$G/wave_check.py" "$WAV" $RATE || fail "the WAV file is not what the guest played"
  # It must also notice these. The words are what it falsifies.
  for fault in pitch voice end; do
    python3 -I "$G/wave_check.py" "$WAV" $RATE $fault > "$RUN/$fault.txt" 2>&1 &&
      fail "wave_check.py misses a wrong $fault"
    tail -n 1 "$RUN/$fault.txt"
  done
  for complaint in "pitch.txt:note 1: frequency" "voice.txt:chord: level at 700 Hz" \
      "end.txt:17 sounds"; do
    grep -q "^wave: ${complaint#*:}" "$RUN/${complaint%%:*}" || fail "no complaint in ${complaint%%:*}"
  done
}
