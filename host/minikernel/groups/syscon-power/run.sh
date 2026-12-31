# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The board has the device by itself.
DRIVE=drive.py

verify() {
  bindings syscon_power 1
  bindings giomap 1
  want "^plat test@100000 sifive,test1 reg0 100000\+1000\$" "test finisher from the device tree"
  want "^udi: bound syscon_power +#0 to plat test@100000\$" "binding to it"
  count "^mk: minikernel " 4 "starts of the kernel"
  result 4
}
