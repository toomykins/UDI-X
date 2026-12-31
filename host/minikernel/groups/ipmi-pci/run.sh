# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# QEMU 8.2 takes one simulated and one external BMC, not two of a kind. So each
# boot has the simulator behind one interface and ipmi_bmc.py behind the other.
# Both interfaces are functions of one slot with the same INTA pin, so they
# share an interrupt line. "polled" runs on the older PC board.
[ "$VARIANT" = polled ] || MACHINE=${MK_MACHINE:-q35}
case $MACHINE in q35*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
case $VARIANT in badfru|nobmc) ;; *) DRIVE=../common/ipmi_bmc.py ;; esac
FRU=2048

SIM=kcs OUTSIDE=bt
[ "$VARIANT" != swapped ] || SIM=bt OUTSIDE=kcs
DEV="-device ipmi-bmc-sim,id=bmc-$SIM,mfg_id=0x1a2b3c,product_id=0x4d5e"
DEV="$DEV,guid=00112233-4455-6677-8899-aabbccddee11"
DEV="$DEV,frudatafile=fru,fruareasize=$FRU"
DEV="$DEV -device pci-ipmi-kcs,bus=$BUS,addr=5.0,multifunction=on,bmc=bmc-kcs"
if [ "$VARIANT" = badfru ]; then
  GUEST_FAILS=1
else
  DEV="-chardev socket,id=wire,path=bmc,server=on,wait=off $DEV"
  DEV="-device ipmi-bmc-extern,id=bmc-$OUTSIDE,chardev=wire $DEV"
  DEV="$DEV -device pci-ipmi-bt,bus=$BUS,addr=5.1,bmc=bmc-bt"
fi

prepare() {
  pattern 11 $FRU > "$RUN/fru"
  if [ "$VARIANT" = badfru ]; then
    # One bit in the last byte, to show that the guest compares all of them.
    python3 -I - "$RUN/fru" <<'EOF'
import sys
with open(sys.argv[1], "r+b") as f:
    f.seek(-1, 2)
    byte = f.read(1)[0]
    f.seek(-1, 2)
    f.write(bytes([byte ^ 0x10]))
EOF
  fi
  keep "$RUN/fru"
}

verify() {
  units=2
  case $VARIANT in badfru|nobmc) units=1 ;; esac
  bindings udi_ipmi $units
  bindings giomap $units
  want "^udi_ipmi: $SIM: device 20, IPMI 2\.0, maker 1a2b3c, product 4d5e\$" "device ID"
  unchanged "$RUN/fru"
  case $VARIANT in
  badfru)
    result 1
    want "^FAIL: kcs FRU byte 2047 " "report of the changed byte"
    ;;
  nobmc)
    # three times: ten attempts, of which the last ends the bind
    result 1
    count "^udi_ipmi: bt: the BMC is not ready, code d2\$" 27 "attempts at BT"
    count "^udi_ipmi: bind failed: no BMC\$" 3 "refusals of BT"
    count "^udi_ipmi: kcs: ready, with interrupts\$" 3 "bindings of KCS"
    ;;
  polled)
    result 9
    want "^udi_ipmi: kcs: no interrupt line\$" "bind without an interrupt"
    want "^udi_ipmi: bt: the BMC refuses interrupts\$" "refusal of interrupts"
    count "^udi_ipmi: (kcs|bt): unbound after 0 interrupts\$" 2 "unbinds"
    ;;
  *)
    result 18
    want "^PASS: $SIM FRU .* [1-9][0-9]* interrupts" "interrupts with the simulator"
    want "^PASS: $OUTSIDE messages .* [1-9][0-9]* interrupts" "interrupts with ipmi_bmc.py"
    count "^udi_ipmi: (kcs|bt): unbound after [1-9][0-9]* interrupts\$" 2 "unbinds"
    # after INTx went off, and after the BMC reset
    count "^udi_ipmi: $SIM: interrupt lost, turning them on again\$" 2 "repairs"
    want "^udi_ipmi: $OUTSIDE: the interface does not recover\$" "stuck interface"
    ;;
  esac
}
