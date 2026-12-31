# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The plain boot has three memory devices on the root bus. "switch" has only the
# mailbox of a switch there. The switch itself and the memory device below it are
# behind bridges, where the AArch64 kernel does not look.
[ "$ARCH" = arm64 ] || MACHINE=q35
FILE="-object memory-backend-file,share=on"
RAM="-object memory-backend-ram"
if [ -z "$VARIANT" ]; then
  DEV="$RAM,id=v0,size=256M $FILE,id=p0,mem-path=pmem.img,size=256M"
  DEV="$DEV $FILE,id=l0,mem-path=labels0.img,size=128K"
  DEV="$DEV -device cxl-type3,id=m0,bus=pcie.0,addr=4,sn=0x1122334455667788"
  DEV="$DEV,volatile-memdev=v0,persistent-memdev=p0,lsa=l0"
  DEV="$DEV $RAM,id=v1,size=256M $FILE,id=l1,mem-path=labels1.img,size=128K"
  DEV="$DEV -device cxl-type3,id=m1,bus=pcie.0,addr=5,sn=0xa1,volatile-memdev=v1,lsa=l1"
  DEV="$DEV $RAM,id=v2,size=1280M"
  DEV="$DEV -device cxl-type3,id=m2,bus=pcie.0,addr=6,sn=0xa2,volatile-memdev=v2"
  DRIVE=drive.py
else
  [ "$ARCH" = arm64 ] || MACHINE=q35,cxl=on
  DEV="$RAM,id=v0,size=256M -device pxb-cxl,id=c,bus=pcie.0,bus_nr=12"
  DEV="$DEV -device cxl-rp,id=rp,bus=c,port=0,chassis=0,slot=2"
  DEV="$DEV -device cxl-upstream,bus=rp,id=us0,sn=0x51177c"
  DEV="$DEV -device cxl-downstream,bus=us0,id=d1,port=1,chassis=0,slot=4"
  DEV="$DEV -device cxl-downstream,bus=us0,id=d9,port=9,chassis=0,slot=5"
  DEV="$DEV -device cxl-type3,id=m0,bus=d1,sn=0xb0,volatile-memdev=v0"
  DEV="$DEV -device cxl-switch-mailbox-cci,bus=pcie.0,target=us0"
fi

prepare() {
  truncate -s 256M "$RUN/pmem.img"
  pattern 1 131072 > "$RUN/labels0.img"
  pattern 2 131072 > "$RUN/labels1.img"
}

verify() {
  if [ -n "$VARIANT" ]; then
    n=1
    [ "$ARCH" = arm64 ] || n=2
    bindings udi_cxlmem $n
    bindings giomap $n
    want "^udi_cxlmem: mailbox of switch 19e5:a128, serial 000000000051177c\$" \
      "identity of the switch"
    result 4
    return
  fi
  bindings udi_cxlmem 3
  bindings giomap 3
  SIZES="256 MiB volatile, 256 MiB persistent, 131072 bytes of labels"
  want "^udi_cxlmem: serial 1122334455667788, $SIZES\$" \
    "identity of the first device"
  want "^udi_cxlmem: command 4400 is running\$" "sanitizing when the driver was loaded again"
  result 13
}
