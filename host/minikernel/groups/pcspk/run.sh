# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The speaker and the timer belong to the machine. QEMU plays into a WAV file
# in the speaker's own format, 32000 Hz, 8 bits, mono, so nothing is resampled.
# Guest and sound share one clock, or a pause of the host would leave a gap.
OPTIONS="$OPTIONS -icount shift=3,sleep=off"
WAV=$RUN/pcspk.wav
[ "$VARIANT" != q35 ] || MACHINE=q35
if [ "$VARIANT" != mute ]; then
  MACHINE=$MACHINE,pcspk-audiodev=snd
fi
# The audio timer decides when a change is heard. Its usual 10 ms are coarse.
DEV="-audiodev wav,id=snd,timer-period=1000,path=$WAV,out.frequency=32000,out.channels=1,out.format=u8"

verify() {
  bindings udi_pcspk 1
  bindings giomap 1
  want "^isa 5043:0800 reg0 io 61\+1 reg1 io 42\+2\$" "declaration of the speaker"
  count "^udi_pcspk: speaker on timer channel 2\$" 1 "speakers"
  count "^udi_pcspk: bind failed: no speaker port\$" 1 "refused devices"
  want "^udi_pcspk: unbound after [1-9][0-9]* tones\$" "driver unbind"
  reject "does not respond" "hardware trouble"
  result 6
  if [ "$VARIANT" = mute ]; then
    # The registers work the same without a sound backend.
    [ ! -s "$WAV" ] || fail "sound from a speaker without a backend"
    return
  fi
  python3 -I "$G/wave_check.py" "$WAV" || fail "the WAV file is not what the guest played"
  # It must also notice a pitch that is 0.5 % off, and a tone 10 ms too short.
  for fault in pitch time; do
    python3 -I "$G/wave_check.py" "$WAV" $fault > "$RUN/$fault.txt" 2>&1 &&
      fail "wave_check.py misses a wrong $fault"
    grep "^wave: tone 1: " "$RUN/$fault.txt" || fail "no complaint about a wrong $fault"
  done
}
