# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Two cards with two cores each. The first cores share the bus can0, the
# second cores can1. Slots 5 and 7 have different interrupt lines, 5 and 9 the
# same one. In the variant "cut" the cards have no bus in common. In
# "sja1000" the second card is one with that controller, on can0.
case $MACHINE in virt*|q35*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
CARDS=2 UNITS=4
DEV="-object can-bus,id=can0 -object can-bus,id=can1"
DEV="$DEV -device ctucan_pci,bus=$BUS,addr=5.0,canbus0=can0,canbus1=can1"
case $VARIANT in
'')
  DRIVE=drive.py
  DEV="$DEV -device ctucan_pci,bus=$BUS,addr=7.0,canbus0=can0,canbus1=can1" ;;
cut)
  GUEST_FAILS=1
  DEV="$DEV -object can-bus,id=can2 -object can-bus,id=can3"
  DEV="$DEV -device ctucan_pci,bus=$BUS,addr=7.0,canbus0=can2,canbus1=can3" ;;
sja1000)
  CARDS=1 UNITS=3
  DEV="$DEV -device kvaser_pci,bus=$BUS,addr=9.0,canbus=can0" ;;
esac

verify() {
  bindings udi_ctucan $CARDS
  bindings giomap $UNITS
  count "^udi_ctucan: core [01], version 2\.2\$" $((CARDS * 2)) "core versions"
  if [ "$VARIANT" = cut ]; then
    result 3
    want "^FAIL: ctucan classic: unit 2 received nothing\$" "report of the missing frame"
    return
  fi
  want "^PASS: ctucan streams .* [1-9][0-9]* interrupts\$" "interrupts"
  count "^udi_ctucan: unbound after [1-9][0-9]* interrupts\$" $CARDS "unbinds"
  if [ "$VARIANT" = sja1000 ]; then
    bindings udi_sja1000 1
    result 5
    reject "without an interrupt" "frame rescued by a timer"
    return
  fi
  result 19
  count "^udi_ctucan: sent without an interrupt\$" 1 "frame rescued by the timer"
  count "^udi_ctucan: core 0 does not answer\$" 1 "report of the absent device"
}
