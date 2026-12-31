# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# A CXL host bridge with a window of 1 GiB for memory below it. "pc" has a device
# on a machine without extended configuration space.
FILE="-object memory-backend-file,share=on,size=256M"
M0="$FILE,id=p0,mem-path=pmem0.img -object memory-backend-ram,id=l0,size=4K"
M0="$M0 -device cxl-type3,id=m0,sn=0xc0,persistent-memdev=p0,lsa=l0"
BRIDGE="-device pxb-cxl,id=c,bus=pcie.0,bus_nr=12"
BRIDGE="$BRIDGE -device cxl-rp,id=rp0,bus=c,port=0,chassis=0,slot=2"
MACHINE=q35,cxl=on,cxl-fmw.0.targets.0=c,cxl-fmw.0.size=1G
DRIVE=drive.py
[ "$VARIANT" != firmware ] || DRIVE=
case $VARIANT in
""|firmware)
  DEV="$BRIDGE $M0,volatile-memdev=v0,bus=rp0 $FILE,id=v0,mem-path=vmem0.img" ;;
interleave)
  DEV="$BRIDGE $M0,bus=rp0 -device cxl-rp,id=rp1,bus=c,port=1,chassis=0,slot=3"
  DEV="$DEV $FILE,id=p1,mem-path=pmem1.img -object memory-backend-ram,id=l1,size=4K"
  DEV="$DEV -device cxl-type3,id=m1,bus=rp1,sn=0xc1,persistent-memdev=p1,lsa=l1" ;;
switch)
  DEV="$BRIDGE -device cxl-upstream,bus=rp0,id=us0,sn=0x51177c"
  DEV="$DEV -device cxl-downstream,bus=us0,id=d1,port=1,chassis=0,slot=4 $M0,bus=d1"
  DEV="$DEV -device cxl-downstream,bus=us0,id=d2,port=2,chassis=0,slot=5"
  DEV="$DEV -object memory-backend-ram,id=v1,size=256M"
  DEV="$DEV -device cxl-type3,id=m1,bus=d2,sn=0xc1,volatile-memdev=v1"
  DEV="$DEV -device cxl-switch-mailbox-cci,bus=pcie.0,target=us0" ;;
pc)
  MACHINE=pc DEV="$M0,bus=pci.0" DRIVE= ;;
esac

prepare() {
  # A place for each file is enough: the holes read as zeros.
  for f in pmem0 pmem1 vmem0; do
    pattern 1 65536 > "$RUN/$f.img"
    truncate -s 256M "$RUN/$f.img"
  done
}

verify() {
  case $VARIANT in
  "")         bindings udi_cxlmem 1; result 4 ;;
  interleave) bindings udi_cxlmem 2; result 2 ;;
  switch)     bindings udi_cxlmem 3; result 3 ;;
  firmware)
    bindings udi_cxlmem 1
    count "^udi_cxlmem: bind failed: a decoder is set up in an unknown way\$" 2 \
      "refusals with the right reason"
    want "^udi_cxlmem: CXL.mem is locked off\$" "reason of the refused MAP"
    result 4 ;;
  pc)
    bindings udi_cxlmem 0
    count "^udi_cxlmem: bind failed: no CXL register locator in extended configuration space\$" 4 \
      "refusals with the right reason"
    result 1 ;;
  esac
}
