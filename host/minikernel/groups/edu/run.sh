# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# edu shares its slot with a function that has an I/O BAR and one that has a
# 128 MiB 64-bit BAR, to test the kernel's PCI code as well.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
MASK=0xffffffff
if [ "$VARIANT" = narrow ]; then
  # Address lines are missing, so DMA goes to the wrong place. The guest has
  # to notice, which shows that its comparison can fail.
  MASK=0xfff GUEST_FAILS=1
fi
DEV="-device pci-testdev,bus=$BUS,addr=5.0,multifunction=on"
DEV="$DEV -device edu,id=edu0,bus=$BUS,addr=5.1,dma_mask=$MASK"
DEV="$DEV -object memory-backend-ram,id=shared,size=128M,share=on"
DEV="$DEV -device ivshmem-plain,bus=$BUS,addr=5.2,memdev=shared"
DRIVE=drive.py

verify() {
  bindings udi_edu 1
  bindings giomap 1
  want "^udi_edu: version 1\.0\$" "device version from the driver"
  if [ "$VARIANT" = narrow ]; then
    result 3
    want "^FAIL: edu DMA: 4096 bytes at 0, byte 0 " "report of the wrong DMA data"
    return
  fi
  result 11
  want "^PASS: edu factorial .* [1-9][0-9]* interrupts" "factorial interrupt"
  want "^PASS: edu DMA .* [1-9][0-9]* interrupts" "DMA interrupt"
  count "^udi_edu: finished without an interrupt\$" 2 "operations rescued by the timer"
  want "^PASS: a line that stays up interrupts again, three times\$" "repeated interrupts"
  want "^udi_edu: unbound after [1-9][0-9]* interrupts\$" "driver unbind"
}
