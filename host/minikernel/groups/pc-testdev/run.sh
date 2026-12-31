# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# trace.log gets every write that a device model has seen, while drive.py has
# the trace event on. The device has no properties: its addresses are fixed.
DEV="-device pc-testdev -D trace.log"
DRIVE=drive.py
case $VARIANT in
  q35) MACHINE=q35 ;;
  absent) DEV= DRIVE= ;;		# declared to the guest, but not there
esac

verify() {
  want "^isa 5043:7e57 reg0 io e0\+c reg1 io 2000\+18 reg2 mem ff000000\+10000 irq 5\$" "declaration"
  if [ "$VARIANT" = absent ]; then
    bindings udi_qtestdev 0
    bindings giomap 0
    want "^udi_qtestdev: bind failed: no pc-testdev at these ports\$" "refusal"
    result 1
    return
  fi
  bindings udi_qtestdev 1
  bindings giomap 1
  want "^udi_qtestdev: pc-testdev on line 5\$" "bind message"
  if [ "$VARIANT" = masked ]; then
    count "^udi_qtestdev: no interrupt on line 5\$" 1 "timeout"
    want "^udi_qtestdev: unbound after 2 interrupts\$" "driver unbind"
    result 2
    return
  fi
  want "^udi_qtestdev: unbound after 10 interrupts\$" "driver unbind"
  result 7
}
