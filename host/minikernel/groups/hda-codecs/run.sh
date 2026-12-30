# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# drive.py plays the part of the sound card, see README.md. QEMU's D-Bus audio
# backend has no peers but drive.py: p2p means that there is no message bus.
CONTROLLER=ich9-intel-hda CODEC=hda-duplex
case $VARIANT in
  micro) CODEC=hda-micro; [ "$ARCH" != x86_64 ] || MACHINE=q35 ;;
  nomixer) CONTROLLER=intel-hda CODEC=hda-duplex,mixer=off ;;
  badinput) GUEST_FAILS=1 ;;
esac
case $MACHINE in pc) BUS=pci.0 ;; *) BUS=pcie.0 ;; esac
# The codec and the guest share the instruction clock, as in the hda group: a
# pause of the host must not let samples pass while the guest stands still.
DEV="-icount shift=3,sleep=off"
# Each stream format gets a voice of its own, so nothing is resampled.
DEV="$DEV -audiodev dbus,id=snd,in.fixed-settings=off,out.fixed-settings=off"
DEV="$DEV -display dbus,p2p=yes,audiodev=snd"
DEV="$DEV -qmp unix:qmp,server=on,wait=off"
DEV="$DEV -device $CONTROLLER,id=hda,bus=$BUS,addr=6 -device $CODEC,bus=hda.0,audiodev=snd"
DRIVE=drive.py

prepare() {
  "$QEMU" -audiodev help | grep -qx dbus ||
    die "$QEMU has no D-Bus audio (Ubuntu: qemu-system-modules-opengl)"
}

verify() {
  bindings udi_hda 1
  bindings audiomap 1
  # the terminals tell the codecs apart
  case $VARIANT in
    micro) OUT_USE=0x0301 IN_USE=0x0201 ;;
    *) OUT_USE=0x0603 IN_USE=0x0603 ;;
  esac
  want "^hda: terminal 0: pin 0x03 usage $OUT_USE " "output terminal $OUT_USE"
  want "^hda: terminal 1: pin 0x05 usage $IN_USE " "input terminal $IN_USE"
  case $CONTROLLER in ich9*) ID=293e ;; *) ID=2668 ;; esac
  want "^hda: 8086:$ID " "controller 8086:$ID"
  if [ "$VARIANT" = badinput ]; then
    result 3
    want "^FAIL: hda capture 48000 Hz: frame 544 of buffer 19 is 4e20, deee, expected 4e20, deef\$" \
      "report of the corrupted frame"
    return
  fi
  result 10
  want "^hda: unbound " "driver unbind"
}
