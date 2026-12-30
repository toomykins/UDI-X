# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# COM2. The kernel's console is COM1.
IRQ=3
if [ "$VARIANT" = wrongirq ]; then
  # The driver's timer still moves the data. The guest has to notice that no
  # interrupt arrives on the declared line.
  IRQ=5 GUEST_FAILS=1
fi
DEV="-chardev socket,id=wire,path=wire,server=on,wait=off"
DEV="$DEV -device isa-serial,index=1,iobase=0x2f8,irq=$IRQ,chardev=wire"
DRIVE=../common/port.py

verify() {
  bindings udi_uart 1
  bindings serialmap 1
  want "^isa 5043:0501 reg0 io 2f8\+8 irq 3\$" "declaration of COM2"
  want "^udi: bound udi_uart +#0 to isa 5043:0501\$" "binding to COM2"
  if [ "$VARIANT" = wrongirq ]; then
    result 3
    want "^FAIL: port: only 0 interrupts on line 3\$" "report of the missing interrupts"
    return
  fi
  result 7
}
