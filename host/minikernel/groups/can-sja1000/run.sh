# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Two cards on one or two emulated CAN buses. No CAN interface of the host.
# Slots 5 and 7 have different interrupt lines, 5 and 9 the same one.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
DEV="-object can-bus,id=can0 -object can-bus,id=can1"
CARDS=2 UNITS=4 PASSED=15
case $VARIANT in
'')	# one controller each
	UNITS=2 PASSED=14
	DEV="$DEV -device kvaser_pci,bus=$BUS,addr=5,canbus=can0"
	DEV="$DEV -device kvaser_pci,bus=$BUS,addr=7,canbus=can0" ;;
apart)	# the frames go nowhere, and the guest has to notice
	UNITS=2 PASSED=2 GUEST_FAILS=1
	DEV="$DEV -device kvaser_pci,bus=$BUS,addr=5,canbus=can0"
	DEV="$DEV -device kvaser_pci,bus=$BUS,addr=7,canbus=can1" ;;
mixed)	# three controllers on one bus, two cards on one interrupt line
	UNITS=3
	DEV="$DEV -device kvaser_pci,bus=$BUS,addr=5,canbus=can0"
	DEV="$DEV -device mioe3680_pci,bus=$BUS,addr=9,canbus0=can0,canbus1=can0" ;;
*)	# each card has a controller on either bus
	DEV="$DEV -device ${VARIANT}_pci,bus=$BUS,addr=5,canbus0=can0,canbus1=can1"
	DEV="$DEV -device ${VARIANT}_pci,bus=$BUS,addr=7,canbus0=can0,canbus1=can1" ;;
esac
DRIVE=drive.py

verify() {
  bindings udi_sja1000 $CARDS
  bindings giomap $UNITS
  result $PASSED
  case $VARIANT in
  ''|apart) count "^udi_sja1000: Kvaser PCIcan, 1 controller\$" 2 "Kvaser cards" ;;
  pcm3680) count "^udi_sja1000: Advantech PCM-3680I, 2 controllers\$" 2 "PCM-3680I cards" ;;
  mioe3680) count "^udi_sja1000: Advantech MIOe-3680, 2 controllers\$" 2 "MIOe-3680 cards" ;;
  mixed) count "^udi_sja1000: .*, [12] controllers?\$" 2 "cards" ;;
  esac
  if [ "$VARIANT" = apart ]; then
    want "^FAIL: can frames: 0 to 1: frame 0 did not arrive" "report of the missing frame"
    return
  fi
  want "^PASS: can frames: .* [1-9][0-9]* interrupts" "interrupts for received frames"
  count "^udi_sja1000: sent without an interrupt\$" 1 "frames rescued by the timer"
  # Bus timing of 1000, 800, 125 and 10 kbit/s as in CiA's table for 16 MHz.
  # QEMU has no timing registers, so only the driver can tell.
  for btr in "00 14" "00 16" "03 1c" "31 1c"; do
    want "^udi_sja1000: controller 0 on the bus, BTR $btr\$" "bus timing $btr"
  done
  count "^udi_sja1000: unbound after [1-9][0-9]* interrupts\$" $CARDS "driver unbinds"
}
