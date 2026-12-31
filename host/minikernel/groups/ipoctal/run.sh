# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Three carriers: modules in slots 0, 1 and 3 of the first, one in slot 2 of
# the second, none on the third. Slots 5, 9 and 13 of the PCI bus share an
# interrupt line on all of these machines.
case $MACHINE in pc*) BUS=pci.0 ;; *) BUS=pcie.0 ;; esac
DEV="-device tpci200,id=ipa,bus=$BUS,addr=0x5 -device tpci200,id=ipb,bus=$BUS,addr=0x9"
DEV="$DEV -device tpci200,id=ipc,bus=$BUS,addr=0xd"
port=0
for at in ipa:0 ipa:1 ipa:3 ipb:2; do
  module="-device ipoctal232,bus=${at%:*}.0,slot=${at#*:}"
  for channel in 0 1 2 3 4 5 6 7; do
    wire=$port
    if [ "$VARIANT" = crossed ]; then
      # Two cables are swapped. The guest has to notice, which shows that the
      # test tells ports apart.
      case $port in 1) wire=2 ;; 2) wire=1 ;; esac
      GUEST_FAILS=1
    fi
    DEV="$DEV -chardev socket,id=port$wire,path=port$wire,server=on,wait=off"
    module="$module,chardev$channel=port$wire"
    port=$((port + 1))
  done
  DEV="$DEV $module"
done
DRIVE=drive.py

verify() {
  bindings udi_ipoctal 3
  bindings octmap 32
  bindings serialmap 0
  count "^udi_ipoctal: slot [0-3]: IP-Octal 232\$" 4 "modules found"
  count "^udi_ipoctal: no IP-Octal 232 on the carrier\$" 1 "empty carriers found"
  reject "^udi_ipoctal: (no answer|no interrupt|port |the bridge|the carrier does)" "driver complaint"
  if [ "$VARIANT" = crossed ]; then
    result 4
    count "^udi_ipoctal: the carrier has gone\$" 0 "carriers lost"
    want "^FAIL: port 1: received byte [0-9]+ is " "report of data for another port"
    return
  fi
  count "^udi_ipoctal: the carrier has gone\$" 1 "carriers lost"
  result 15
  want "^PASS: 4096 bytes .* [1-9][0-9]* interrupts" "interrupt count"
}
