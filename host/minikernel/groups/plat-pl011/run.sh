# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
LOG=pci
DEV="-chardev socket,id=wire,path=wire,server=on,wait=off -serial chardev:wire"
DRIVE=../common/port.py

verify() {
  count "^plat " 1 "devices on the platform bus"
  bindings plat_map 1
  bindings pl011 1
  bindings serialmap 1
  want "^plat pl011@9000000 arm,pl011 reg0 9000000\+1000 irq 1 \(level 33\)\$" "UART from the device tree"
  want "^udi: bound pl011 +#0 to plat pl011@9000000\$" "binding to the board's UART"
  want "UARTCLK 24000000 Hz\$" "clock rate from the device tree"
  result 7
}
