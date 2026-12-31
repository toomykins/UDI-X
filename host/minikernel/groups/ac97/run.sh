# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# No host sound device is opened. The plain boot plays into a WAV file, whose
# backend has no input at all. The capture boot uses QEMU's null backend,
# which has both directions and delivers silence.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
# One clock for guest and sound card, or a pause of the host would drain the
# ring while the guest cannot fill it.
OPTIONS="$OPTIONS -icount shift=3,sleep=off"
WAV=$RUN/ac97.wav
if [ "$VARIANT" = capture ]; then
  DEV="-audiodev none,id=snd"
else
  DEV="-audiodev wav,id=snd,path=$WAV,out.frequency=48000,out.channels=2,out.format=s16"
fi
DEV="$DEV -device AC97,bus=$BUS,addr=5.0,audiodev=snd"

prepare() { rm -f "$RUN"/*.wav; }

verify() {
  bindings udi_ac97 1
  bindings audiomap 1
  want "^udi_ac97: codec 83847600, rates 7f and 7f, 63 volume steps\$" "codec report"
  want "^udi_ac97: unbound after [1-9][0-9]* interrupts\$" "driver unbind"
  if [ "$VARIANT" = capture ]; then
    result 11
    reject "^udi_ac97: (stream|no interrupts)" "trouble report"
    return
  fi
  result 16
  count "^PASS: ac97 play .* [1-9][0-9]* interrupts" 8 "segments with interrupts"
  count "^udi_ac97: no interrupts, polling\$" 1 "report of the missing interrupts"
  count "^udi_ac97: stream 1 stands still\$" 1 "report of the engine that stands still"
  python3 -I "$G/wave_check.py" "$WAV" || fail "the WAV file is not what the guest played"
  # The comparison must notice one wrong sample, and one frame too few.
  for fault in sample frame; do
    python3 -I "$G/wave_check.py" "$WAV" "$fault" > "$RUN/$fault.txt" 2>&1 &&
      fail "wave_check.py misses a wrong $fault"
    grep "^wave: 48000 Hz: frame" "$RUN/$fault.txt" || fail "no complaint about a wrong $fault"
  done
}
