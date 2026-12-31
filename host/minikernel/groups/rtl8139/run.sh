# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Two cards in slots that share an interrupt line.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
CARD="-device rtl8139,bus=$BUS"
DEV="-netdev user,id=n0 -netdev stream,id=n1,server=on,addr.type=unix,addr.path=wire"
DEV="$DEV $CARD,addr=4,id=wire,netdev=n1,mac=52:54:00:81:39:0b"
DEV="$DEV $CARD,addr=8,id=user,netdev=n0,mac=52:54:00:81:39:0a"
DRIVE=drive.py
# In this variant the host flips one bit in one frame. The guest has to notice,
# which shows that its comparison can fail.
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

verify() {
  bindings udi_rtl8139 2
  bindings netmap 2
  want "^udi_rtl8139: RTL8139C\+, address 52:54:00:81:39:0a\$" "card a"
  want "^udi_rtl8139: RTL8139C\+, address 52:54:00:81:39:0b\$" "card b"
  if [ "$VARIANT" = corrupt ]; then
    result 2
    want "^FAIL: lengths: frame 700 of 700 bytes, byte 321 " "report of the wrong byte"
    return
  fi
  result 19
  count "^udi_rtl8139: bind failed: (reset did not finish|no chip or no station address)\$" 12 "refusals of an absent card"
  count "^udi_rtl8139: bind failed: no interrupt\$" 12 "refusals without an interrupt"
  want "^PASS: user: .* [1-9][0-9]* interrupts\$" "interrupt"
  count "^udi_rtl8139: transmitter stalled\$" 1 "transmitter stalls"
  count "^udi_rtl8139: receiver stalled\$" 2 "receiver stalls"
  count "^udi_rtl8139: bad receive header " 3 "bad headers"
  want "^udi_rtl8139: 39:0b unbound: .* 0 errors, .* [1-9][0-9]+ wraps\$" "ring wrap in the driver"
  want "^udi_rtl8139: 39:0a unbound: tx 15, 0 errors, 0 dropped; rx 15, 0 errors, 0 missed, 0 overruns, " "clean counters"
}
