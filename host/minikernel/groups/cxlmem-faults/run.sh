# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
[ "$ARCH" = arm64 ] || MACHINE=q35
DEV="-object memory-backend-ram,id=v0,size=256M -object memory-backend-ram,id=p0,size=256M"
DEV="$DEV -object memory-backend-file,share=on,id=l0,mem-path=labels.img,size=128K"
DEV="$DEV -device cxl-type3,id=m0,bus=pcie.0,addr=4,sn=0xd0"
DEV="$DEV,volatile-memdev=v0,persistent-memdev=p0,lsa=l0"

prepare() {
  pattern 1 131072 > "$RUN/labels.img"
}

verify() {
  bindings udi_cxlmem 1
  bindings giomap 1
  want "^udi_cxlmem: command 0300 timed out\$" "timeout of a command"
  result 10
}
