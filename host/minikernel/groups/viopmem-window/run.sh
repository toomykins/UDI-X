# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The address is not the one that QEMU would choose. test.c has it too.
DEV="-m maxmem=2G"
DEV="$DEV -object memory-backend-file,id=file,mem-path=pmem.img,size=2M,share=on"
DEV="$DEV -device virtio-pmem-pci,id=pmem0,memdev=file,memaddr=0x110000000"
DEV="$DEV -D trace.log -d trace:virtio_pmem_flush_done"
DRIVE=drive.py

prepare() {
  pattern 1 2097152 > "$RUN/pmem.img"
}

verify() {
  bindings viopmem 1
  bindings giomap 1
  want "^viopmem: 00000000:00200000 bytes at 00000001:10000000\$" "address of the memory"
  result 6
  want "^viopmem: released after 1 requests, 0 failed\$" "end of the driver"
  cmp "$RUN/expected.img" "$RUN/pmem.img" || fail "pmem.img at the end"
}
