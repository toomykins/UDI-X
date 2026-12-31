# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# trace.log gets every write that a device model has seen, while drive.py has
# the trace event on.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
DEV="-device pci-testdev,bus=$BUS,addr=5"
DEV="$DEV -device pci-testdev,bus=$BUS,addr=7,membar=64M -D trace.log"
DRIVE=drive.py

verify() {
  bindings udi_qtestdev 2
  bindings giomap 2
  want "^udi_qtestdev: pci-testdev without a memory window\$" "first device"
  want "^udi_qtestdev: pci-testdev with a memory window\$" "second device"
  count "^udi_qtestdev: unbound after 0 interrupts\$" 2 "driver unbind"
  result 7
}
