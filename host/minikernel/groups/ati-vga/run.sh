# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# -vga none keeps QEMU from adding an adapter of its own. No driver takes the
# bochs-display: it shows drive.py the EDID that QEMU gives its monitors.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
CARD="-device ati-vga,id=screen,bus=$BUS,addr=10"
OTHER="-device ati-vga,id=other,bus=$BUS,addr=14,model=rv100"
DRIVE=drive.py
OWN_EDID=
case $VARIANT in
  "")       DEV="$CARD" ;;
  rv100)    DEV="$CARD,model=rv100,vgamem_mb=32" ;;
  # The device draws its cursor into the picture, where a screendump has it.
  leftover) DEV="$CARD,guest_hwcursor=on" ;;
  bare)     DEV="$CARD,vgamem_mb=8,romfile="
            # Only this QEMU has an EEPROM for the monitor's bus. The device
            # that is added last answers first.
            [ "$ARCH" != arm64 ] || OWN_EDID=1 ;;
  badedid)  DEV="$CARD -device i2c-echo,bus=ati-vga.ddc,address=0x50" ;;
  noirq)    DEV="$CARD,vgamem_mb=128" ;;
  pair)     DEV="$CARD $OTHER" ;;
  nobar|nofb) DEV="$CARD" DRIVE= ;;	# the guest takes one of the BARs away
  tiny)     DEV="$CARD,vgamem_mb=2" DRIVE= ;;
esac
DEV="-vga none -device bochs-display,bus=$BUS,addr=f $DEV"
# QEMU rounds the file up to a sector, and then wants an EEPROM of that size.
[ -z "$OWN_EDID" ] || DEV="$DEV -drive if=none,id=edid,format=raw,file=edid.img \
  -device at24c-eeprom,bus=ati-vga.ddc,address=0x50,rom-size=512,address-size=1,drive=edid"

prepare() {
  [ -n "$OWN_EDID" ] || return 0
  python3 -I "$G/drive.py" edid "$RUN/edid.img"
  keep "$RUN/edid.img"
}

verify() {
  case $VARIANT in
    nobar|nofb|tiny)
      bindings udi_ati 0
      bindings aticlient 0
      case $VARIANT in
        tiny)  want "^udi_ati: 00200000 bytes of video memory\$" "refusal of 2 MiB" ;;
        nobar) want "^udi_ati: ID 50461002, BARs [1-9a-f][0-9a-f]* and 00000000\$" \
                 "refusal without registers" ;;
        # The type bits stay.
        nofb)  want "^udi_ati: ID 50461002, BARs 00000008 and [1-9a-f][0-9a-f]*\$" \
                 "refusal without video memory" ;;
      esac
      result 1
      return ;;
    pair)
      bindings udi_ati 2
      bindings aticlient 2
      want "^udi_ati: Rage 128 Pro, 16384 KiB, [0-9]+ modes, EDID\$" "description of the first card"
      want "^udi_ati: RV100, 16384 KiB, [0-9]+ modes, EDID\$" "description of the second card"
      result 6
      return ;;
  esac
  bindings udi_ati 1
  bindings aticlient 1
  case $VARIANT in
    noirq)
      want "^udi_ati: Rage 128 Pro, 65536 KiB, [0-9]+ modes, EDID\$" "description of the card"
      want "^udi_ati: no interrupt, status " "word about the interrupt"
      result 3
      return ;;
    badedid)
      want "^udi_ati: Rage 128 Pro, 16384 KiB, 9 modes, bad EDID\$" "description of the card"
      result 4
      return ;;
    rv100) want "^udi_ati: RV100, 32768 KiB, [0-9]+ modes, EDID\$" "description of the card" ;;
    bare)  want "^udi_ati: Rage 128 Pro, 8192 KiB, [0-9]+ modes, EDID\$" "description of the card" ;;
    *)     want "^udi_ati: Rage 128 Pro, 16384 KiB, [0-9]+ modes, EDID\$" "description of the card" ;;
  esac
  # Only the two boots that turn INTx off may miss the interrupt.
  count "^udi_ati: no vertical blank interrupt\$" 1 "reports of a missing interrupt"
  [ -z "$OWN_EDID" ] || unchanged "$RUN/edid.img"
  # One check more where the driver finds the VGA BIOS's text screen, or what
  # the guest left in the registers.
  case $ARCH-$VARIANT in
    x86_64-|x86_64-rv100|*-leftover) result 14 ;;
    *) result 13 ;;
  esac
}
