# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The machine has the devices by itself. With secure=on it has a second PL061,
# and QEMU starts the kernel where that one can be reached.
[ "$VARIANT" != secure ] || MACHINE=$MACHINE,secure=on
DRIVE=drive.py

verify() {
  if [ "$VARIANT" = secure ]; then
    bindings pl061 2
    bindings giomap 2
    count "^mk: minikernel " 3 "starts of the kernel"
    want "^plat pl061@90b0000 arm,pl061 reg0 90b0000\+1000 irq [0-9]+ \(level 32\)\$" "secure PL061"
    want "^PASS: this is boot 2, after a reset by the driver\$" "last boot"
    result 6
    return
  fi
  bindings pl061 1
  bindings giomap 1
  want "^plat pl061@9030000 arm,pl061 reg0 9030000\+1000 irq [0-9]+ \(level 39\)\$" "PL061 from the device tree"
  want "^udi: bound pl061 +#0 to plat pl061@9030000\$" "binding to the board's PL061"
  want "^udi_pl061: unbound after 4 interrupts\$" "driver unbind"
  result 5
}
