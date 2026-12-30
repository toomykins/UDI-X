# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Slot 5 reaches QEMU's gateway. Slots 6 and 7 exchange raw frames with drive.py,
# slot 7 through the driver with LANCE descriptors.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
nic() { echo "-device pcnet,id=nic$1,netdev=n$1,bus=$BUS,addr=$((5 + $1)).0,romfile=,mac=52:54:00:50:43:0$1"; }
DEV="-netdev user,id=n0 $(nic 0)"
for n in 1 2; do
  DEV="$DEV -netdev stream,id=n$n,server=on,addr.type=unix,addr.path=$RUN/net$n"
  DEV="$DEV $(nic $n)"
done
DRIVE=drive.py
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

verify() {
  bindings udi_pcnet 2
  bindings udi_pcnet16 1
  bindings netmap 3
  if [ "$VARIANT" = corrupt ]; then
    result 2
    want "^FAIL: nic1: frame 1 of 3, 400 bytes: byte 399 " "report of the changed byte"
    return
  fi
  result 29
  count "^udi_pcnet: unbound after [1-9][0-9]* interrupts, " 5 "unbound chips with interrupts"
  count "^udi_pcnet: bind failed: no valid MAC address\$" 3 "multicast addresses refused"
  count "^udi_pcnet: bind failed: not an Am79C970A or Am79C973\$" 3 "absent chips refused"
}
