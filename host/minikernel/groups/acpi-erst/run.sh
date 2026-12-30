# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Three stores, each a file in $RUN: two that QEMU creates, with 256 KiB and
# 4 KiB records, and one full of records that drive.py has made.
[ "$VARIANT $ARCH" != "corrupt x86_64" ] || MACHINE=q35
case $MACHINE in virt*|*q35*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
store() { # <name> <slot> <size> [<device options>]
  DEV="$DEV -object memory-backend-file,id=$1,mem-path=$1.erst,size=$3,share=on"
  DEV="$DEV -device acpi-erst,memdev=$1,bus=$BUS,addr=$2.0$4"
}
DEV=
store big 5 4M ,record_size=262144
store log 6 16M
store small 7 32K ,record_size=4096
DRIVE=drive.py
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

prepare() { python3 -I "$G/drive.py" "$RUN" "$VARIANT"; }

verify() {
  bindings udi_erst 3
  bindings giomap 3
  want "^udi_erst: 0 records of up to 262144 bytes\$" "store with 256 KiB records"
  want "^udi_erst: 100 records of up to 8192 bytes\$" "store made by the host"
  want "^udi_erst: 0 records of up to 4096 bytes\$" "store with 4 KiB records"
  if [ "$VARIANT" = corrupt ]; then
    result 1
    want "^FAIL: erst log: record 20 differs at byte 1000: " "report of the changed byte"
    return
  fi
  result 10
  count "^udi_erst: unbound after [1-9][0-9]* requests\$" 3 "driver unbinds"
  # drive.py has compared the files while QEMU ran. Now it has closed them.
  for name in big log small; do
    cmp "$RUN/$name.want" "$RUN/$name.erst" || fail "$name.erst differs after the end"
  done
}
