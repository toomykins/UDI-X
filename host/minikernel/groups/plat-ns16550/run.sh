# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
LOG=pci
DEV="-chardev socket,id=wire,path=wire,server=on,wait=off -serial chardev:wire"
DRIVE=../common/port.py

verify() {
  count "^plat " 1 "devices on the platform bus"
  bindings plat_map 1
  bindings udi_uart 1
  bindings serialmap 1
  want "^plat serial@10000000 ns16550a reg0 10000000\+100 irq 1 \(level 10\)\$" "UART from the device tree"
  want "^udi: bound udi_uart +#0 to plat serial@10000000\$" "binding to the board's UART"
  result 7
}
