# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Two igb functions whose slots share an interrupt line. The first is wired to
# drive.py and tested in detail. The second talks to QEMU's user network
# through the ordinary mapper.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1
prepare() { rm -f "$RUN/wire"; }
DEV="-netdev stream,id=wire,server=on,addr.type=unix,addr.path=$RUN/wire"
DEV="$DEV -device igb,id=nic,bus=$BUS,addr=4,netdev=wire,mac=52:54:00:1b:00:82,romfile="
DEV="$DEV -netdev user,id=user"
DEV="$DEV -device igb,bus=$BUS,addr=8,netdev=user,mac=52:54:00:1b:00:83,romfile="
DRIVE=drive.py

verify() {
  bindings udi_igb 2
  bindings igbnsr 1
  bindings netmap 1
  count "^udi_igb: 82576 port 0, 52:54:00:1b:00:8[23]\$" 2 "addresses from the driver"
  count "^udi_igb: PHY [0-9a-f]{8}\$" 2 "PHY identifiers"
  if [ "$VARIANT" = corrupt ]; then
    result 4
    want "^FAIL: igb receive: frame 25 of [0-9]+ bytes is wrong at 14 " "report of the wrong byte"
    return
  fi
  result 19
  reject "^udi_igb: (register|reset failed|the PHY does)" "complaint of the driver"
  count "^udi_igb: the PHY is not free\$" 1 "report of the busy PHY"
  count "^udi_igb: the transmitter hangs\$" 1 "hang report"
  # The user NIC has little to do. More interrupts would be its neighbour's.
  # It takes 7. The test NIC takes some 100 on a quiet host and up to 330 on a
  # busy one, where fewer frames share an interrupt.
  count "^udi_igb: unbound after ([5-9]|[1-9][0-9]+)[0-9] interrupts, 3 resets\$" 1 "unbind of the test NIC"
  count "^udi_igb: unbound after ([1-4][0-9]|[1-9]) interrupts, 0 resets\$" 1 "unbind of the user NIC"
}
