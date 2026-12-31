# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# No host sound device is opened. The plain boot plays into a WAV file, whose
# backend has no input at all. The others use QEMU's null backend, which has
# both directions and delivers silence.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
# One clock for guest and sound card, or a pause of the host would drain the
# ring while the guest cannot fill it.
OPTIONS="$OPTIONS -icount shift=3,sleep=off"
WAV=$RUN/sound.wav
SOUND="-device virtio-sound-pci,bus=$BUS"
case $VARIANT in
  "") DEV="-audiodev wav,id=snd,path=$WAV,out.frequency=48000,out.channels=2,out.format=s16"
      DEV="$DEV $SOUND,audiodev=snd,addr=5.0,streams=3" ;;
  capture) DEV="-audiodev none,id=snd $SOUND,audiodev=snd,addr=5.0" ;;
  faults) DEV="-audiodev none,id=snd $SOUND,audiodev=snd,addr=5.0,streams=4,jacks=2,chmaps=2"
      # A backend for each: QEMU's mixer waits for every running stream, and a
      # device that has failed no longer gets samples.
      for n in 6 7 8; do
        [ $n = 8 ] && streams=10 || streams=2
        DEV="$DEV -audiodev none,id=snd$n $SOUND,audiodev=snd$n,addr=$n.0,streams=$streams"
      done ;;
esac

prepare() { rm -f "$RUN"/*.wav; }

verify() {
  reject "^udi: bound audiomap " "shared audio client"
  if [ "$VARIANT" = faults ]; then
    bindings viosnd 4
    bindings sndclient 4
    result 19
    return
  fi
  bindings viosnd 1
  bindings sndclient 1
  if [ "$VARIANT" = capture ]; then
    want "^viosnd: 2 streams, 0 jacks, 0 channel maps\$" "configuration"
    result 11
    return
  fi
  want "^viosnd: 3 streams, 0 jacks, 0 channel maps\$" "configuration"
  count "^viosnd: stream 2 stands still\$" 1 "report of the stream that stands still"
  result 19
  python3 -I "$G/wave_check.py" "$WAV" || fail "the WAV file is not what the guest played"
  # The comparison must notice one wrong sample, and one frame too few.
  for fault in sample frame; do
    python3 -I "$G/wave_check.py" "$WAV" "$fault" > "$RUN/$fault.txt" 2>&1 &&
      fail "wave_check.py misses a wrong $fault"
    grep "^wave: S16: frame" "$RUN/$fault.txt" || fail "no complaint about a wrong $fault"
  done
}
