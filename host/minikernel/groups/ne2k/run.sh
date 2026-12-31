# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Two cards in slots that share an interrupt line.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
CARD="-device ne2k_pci,bus=$BUS,romfile="
DEV="-netdev user,id=n0 -netdev stream,id=n1,server=on,addr.type=unix,addr.path=wire"
DEV="$DEV $CARD,addr=4,id=wire,netdev=n1,mac=52:54:00:80:29:0b"
DEV="$DEV $CARD,addr=8,id=user,netdev=n0,mac=52:54:00:80:29:0a"
DRIVE=drive.py
# In this variant the host flips one bit in one frame. The guest has to notice,
# which shows that its comparison can fail.
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

verify() {
  bindings ne2000 2
  bindings netmap 2
  if [ "$VARIANT" = corrupt ]; then
    result 2
    want "^FAIL: lengths: frame 700 of 700 bytes, byte 321 " "report of the wrong byte"
    return
  fi
  result 15
  # An environment that gives up the driver tries the card twice in each load.
  case $(grep -Ec "^ne2000: no usable card " "$RUN/log") in
  3 | 6) ;;
  *) fail "not 3 or 6 refusals in three loads" ;;
  esac
  count "^ne2000: bad receive header, reset\$" 4 "lost places in the ring"
  count "^ne2000: transmitter stands still, reset\$" 1 "transmitter stalls"
  want "^PASS: user: .* [1-9][0-9]* interrupts\$" "interrupt"
}
