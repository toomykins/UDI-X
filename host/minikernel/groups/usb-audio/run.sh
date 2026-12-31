# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The sound card plays into a WAV file. No host sound device is opened.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
WAV=$RUN/usb.wav PACKETS=$RUN/usb.pcap
HC=qemu-xhci SOUND= SECOND=
case $VARIANT in
uhci) HC=piix3-usb-uhci ;;
ohci) HC=pci-ohci ;;
pair) SECOND="-audiodev none,id=snd2 -device usb-audio,bus=hc.0,audiodev=snd2" ;;
multi) SOUND=,multi=on,pcap=$PACKETS ;;
esac
DEV="-audiodev wav,id=snd,path=$WAV,out.frequency=48000,out.channels=2,out.format=s16"
DEV="$DEV -device $HC,id=hc,bus=$BUS,addr=5.0"
case $VARIANT in unplug|cards) DRIVE=drive.py ;; esac
if [ -z "$DRIVE" ]; then
  # One clock for guest and sound card, or a pause of the host would leave the
  # sound card without samples.
  OPTIONS="$OPTIONS -icount shift=3,sleep=off"
fi
if [ "$VARIANT" = cards ]; then
  DEV="$DEV -chardev socket,id=card,path=card,server=on,wait=off -device usb-redir,bus=hc.0,chardev=card"
else
  DEV="$DEV -device usb-audio,id=sound,bus=hc.0,audiodev=snd$SOUND $SECOND"
fi

prepare() { rm -f "$WAV" "$PACKETS"; }

# check SCRIPT FILE FAULTS: the file must pass, and not with a fault in it.
check() {
  python3 -IB "$G/$1" "$2" || fail "$1: that is not what the guest played"
  for fault in $3; do
    python3 -IB "$G/$1" "$2" "$fault" > "$RUN/$fault.txt" 2>&1 && fail "$1 misses a wrong $fault"
    grep "^[a-z]*: .* \(frame\|packet\) [0-9]* .*" "$RUN/$fault.txt" ||
      fail "no complaint about a wrong $fault"
  done
}

verify() {
  if [ "$VARIANT" = ohci ]; then
    bindings udi_uaudio 0
    want "^udi_uaudio: bind failed: no isochronous transfers on this host controller\$" \
      "reason for the refusal"
    result 1
    return
  fi
  if [ "$VARIANT" = cards ]; then
    want "^udi_uaudio: 1209:0001, 3 formats, up to 8 channels, 2 controls\$" "driver report"
    want "^udi_uaudio: no volume range\$" "refused volume"
    want "^udi_uaudio: bind failed: " "broken card that is refused"
    result 9
    return
  fi
  if [ "$VARIANT" = pair ]; then
    bindings udi_uaudio 2
    bindings audiomap 1
    count "^udi_uaudio: unbound\$" 2 "driver unbinds"
    result 4
    return
  fi
  bindings udi_uaudio 1
  bindings audiomap 1
  reject "^udi_uaudio: (bind failed|no packet|no volume)" "trouble report"
  case $VARIANT in
  multi)
    want "^udi_uaudio: 46f4:0002, 3 formats, up to 8 channels, 2 controls\$" "driver report"
    result 7
    check packet_check.py "$PACKETS" "sample packet" ;;
  unplug)
    count "^udi_uaudio: 46f4:0002, 1 formats, up to 2 channels, 2 controls\$" 2 "driver reports"
    count "^udi_uaudio: unbound\$" 2 "driver unbinds"
    result 4 ;;
  *)
    want "^udi_uaudio: 46f4:0002, 1 formats, up to 2 channels, 2 controls\$" "driver report"
    want "^udi_uaudio: unbound\$" "driver unbind"
    result 13
    check wave_check.py "$WAV" "sample frame" ;;
  esac
}
