# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# With secure=on the board has a second UART, QEMU's second -serial, and the
# kernel starts in the secure world, the only one that sees it.
MACHINE=$MACHINE,secure=on
LOG=pci
FIRST=port0 SECOND=port1
# Two cables are swapped. The guest has to notice.
[ "$VARIANT" != crossed ] || FIRST=port1 SECOND=port0 GUEST_FAILS=1
DEV="-chardev socket,id=port0,path=$FIRST,server=on,wait=off -serial chardev:port0"
DEV="$DEV -chardev socket,id=port1,path=$SECOND,server=on,wait=off -serial chardev:port1"
DRIVE=drive.py

verify() {
  count "^plat " 2 "devices on the platform bus"
  want "^plat pl011@9000000 arm,pl011 reg0 9000000\+1000 irq [0-9]+ \(level 33\)\$" "UART of both worlds"
  want "^plat pl011@9040000 arm,pl011 reg0 9040000\+1000 irq [0-9]+ \(level 40\)\$" "secure UART"
  want "^udi: bound pl011 +#[01] to plat pl011@9000000\$" "binding to the first UART"
  want "^udi: bound pl011 +#[01] to plat pl011@9040000\$" "binding to the secure UART"
  bindings pl011 2
  bindings portsmap 2
  bindings serialmap 0
  if [ "$VARIANT" = crossed ]; then
    result 3
    want "^FAIL: port [01]: received byte 0 is wrong\$" "report of data for the other port"
    return
  fi
  result 6
}
