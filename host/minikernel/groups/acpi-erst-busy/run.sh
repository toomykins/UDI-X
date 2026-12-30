# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
case $MACHINE in virt*|*q35*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
DEV="-object memory-backend-file,id=store,mem-path=store.erst,size=64K,share=on"
DEV="$DEV -device acpi-erst,memdev=store,bus=$BUS,addr=5.0"

# word <offset>: a 32-bit number of the store's file, see acpi_erst.rst
word() { od -An -tu4 -j "$1" -N 4 "$RUN/store.erst" | tr -d ' '; }

verify() {
  bindings udi_erst 1
  bindings giomap 1
  result 5
  count "^udi_erst: action 0 timed out\$" 1 "writes that timed out"
  # The records 1, 2 and 4 in the first slots. The host sees the header only.
  # Record 3 was refused.
  got="$(word 20) $(word 32) $(word 40) $(word 48) $(word 56)"
  [ "$got" = "3 1 2 4 0" ] || fail "record count and IDs in the file: $got"
}
