# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# As in ipmi-pci, one interface has the simulated BMC and the other
# ipmi_bmc.py. The simulated one is at QEMU's default address and line. The
# lines cannot be shared, so the other has another one.
[ "$VARIANT" = swapped ] || MACHINE=${MK_MACHINE:-q35}
case $VARIANT in absent|badfru) ;; *) DRIVE=../common/ipmi_bmc.py ;; esac
FRU=2048

SIM=kcs OUTSIDE=bt
KCS= BT=,irq=7
case $VARIANT in
  swapped) SIM=bt OUTSIDE=kcs KCS=,irq=7 BT= ;;
  polled)  KCS=,ioport=0xca8,irq=0 BT=,ioport=0x1e4,irq=0 ;;
esac
DEV="-device ipmi-bmc-sim,id=bmc-$SIM,mfg_id=0x1a2b3c,product_id=0x4d5e"
DEV="$DEV,guid=00112233-4455-6677-8899-aabbccddee11"
DEV="$DEV,frudatafile=fru,fruareasize=$FRU"
DEV="$DEV -device isa-ipmi-kcs,bmc=bmc-kcs$KCS"
if [ "$VARIANT" = badfru ]; then
  GUEST_FAILS=1
else
  DEV="-chardev socket,id=wire,path=bmc,server=on,wait=off $DEV"
  DEV="-device ipmi-bmc-extern,id=bmc-$OUTSIDE,chardev=wire $DEV"
  DEV="$DEV -device isa-ipmi-bt,bmc=bmc-bt$BT"
fi

[ "$VARIANT" != absent ] || DEV=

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
  if [ "$VARIANT" = absent ]; then
    result 1
    count "^udi_ipmi: kcs: no device\$" 10 "refusals of KCS"
    count "^udi_ipmi: bt: no device\$" 10 "refusals of BT"
    reject "bound udi_ipmi" "binding"
    return
  fi
  units=2
  [ "$VARIANT" != badfru ] || units=1
  bindings udi_ipmi $units
  bindings giomap $units
  count "^udi: bound udi_ipmi +#[01] to isa 5043:0001\$" $units "bindings to ISA devices"
  want "^udi_ipmi: $SIM: device 20, IPMI 2\.0, maker 1a2b3c, product 4d5e\$" "device ID"
  unchanged "$RUN/fru"
  case $VARIANT in
  badfru)
    result 1
    want "^FAIL: kcs FRU byte 2047 " "report of the changed byte"
    ;;
  polled)
    result 9
    count "^udi_ipmi: (kcs|bt): no interrupt line\$" 2 "binds without an interrupt"
    count "^udi_ipmi: (kcs|bt): unbound after 0 interrupts\$" 2 "unbinds"
    ;;
  *)
    result 17
    want "^PASS: $SIM FRU .* [1-9][0-9]* interrupts" "interrupts with the simulator"
    want "^PASS: $OUTSIDE messages .* [1-9][0-9]* interrupts" "interrupts with ipmi_bmc.py"
    count "^udi_ipmi: (kcs|bt): unbound after [1-9][0-9]* interrupts\$" 2 "unbinds"
    # after the line was masked, and after the BMC reset
    count "^udi_ipmi: $SIM: interrupt lost, turning them on again\$" 2 "repairs"
    want "^udi_ipmi: $OUTSIDE: the interface does not recover\$" "stuck interface"
    ;;
  esac
}
