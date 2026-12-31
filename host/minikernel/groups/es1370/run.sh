# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# No host sound device is opened. The plain boot plays into a WAV file, whose
# backend has no input at all. The capture boot uses QEMU's null backend,
# which has both directions and delivers silence.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
# One clock for guest and sound card, or a pause of the host would drain the
# ring while the guest cannot fill it.
# arm64 polls while it waits, so there each instruction takes longer.
[ "$ARCH" = arm64 ] && SHIFT=5 || SHIFT=3
OPTIONS="$OPTIONS -icount shift=$SHIFT,sleep=off"
WAV=$RUN/es1370.wav
if [ "$VARIANT" = capture ]; then
  DEV="-audiodev none,id=snd"
else
  DEV="-audiodev wav,id=snd,path=$WAV,out.frequency=44100,out.channels=2,out.format=s16"
  # drive.py reads the codec writes from this log and stops the trace.
  DEV="$DEV -trace enable=memory_region_ops_write -D $RUN/trace.log"
  DRIVE=drive.py
fi
DEV="$DEV -device ES1370,bus=$BUS,addr=5.0,audiodev=snd"
# An idle second card on the same interrupt line.
[ "$VARIANT" != capture ] || DEV="$DEV -device ES1370,bus=$BUS,addr=9.0,audiodev=snd"

prepare() { rm -f "$RUN"/*.wav "$RUN/trace.log"; }

verify() {
  want "^udi_es1370: unbound after [1-9][0-9]* interrupts\$" "driver unbind"
  if [ "$VARIANT" = capture ]; then
    bindings udi_es1370 2
    bindings es1370client 2
    count "^udi_es1370: unbound after 0 interrupts\$" 1 "idle card that left the interrupts alone"
    result 16
    count "^udi_es1370: stream [12]: bad position [0-9a-f]*0010\$" 2 "reports of a bad position"
    reject "^udi_es1370: (stream [0-9]* |stream 0|no interrupts|bind)" "trouble report"
    return
  fi
  bindings udi_es1370 1
  bindings es1370client 1
  result 23
  count "^PASS: es1370 play .* [1-9][0-9]* interrupts" 14 "segments with interrupts"
  count "^udi_es1370: no interrupts, polling\$" 1 "report of the missing interrupts"
  count "^udi_es1370: stream 2 stands still\$" 1 "report of the engine that stands still"
  python3 -I "$G/wave_check.py" "$WAV" || fail "the WAV file is not what the guest played"
  # The comparison must notice one wrong sample, and one frame too few.
  for fault in sample frame; do
    python3 -I "$G/wave_check.py" "$WAV" "$fault" > "$RUN/$fault.txt" 2>&1 &&
      fail "wave_check.py misses a wrong $fault"
    grep "^wave: DAC1 S16 stereo: frame" "$RUN/$fault.txt" || fail "no complaint about a wrong $fault"
  done
}
