# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# One bulk-only device with all 16 LUNs: a read-only disk (LUN 0), a writable
# one (1), a CD (2), a disk with a bad sector (3), eleven small ones (4 to 14)
# and a slow one for the test client in ../usb-uas/pd.c (15). At SuperSpeed on
# xHCI, at high speed on EHCI.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
HC=qemu-xhci
[ "$VARIANT" != ehci ] || HC=ich9-usb-ehci1

# lun <LUN> <product> <options>
lun() { DEV="$DEV -device scsi-hd,bus=bot.0,lun=$1,vendor=UDI-X,product=$2,ver=1.0,$3"; }
# image <node> <disk number> <read-only>
image() {
  DEV="$DEV -blockdev driver=file,node-name=$1,read-only=$3,filename=$RUN/disk$2.img"
}
DEV="-device $HC,id=hc,bus=$BUS -device usb-bot,id=bot,bus=hc.0,port=1"
DEV="$DEV -object throttle-group,id=limit,x-iops-total=10"
image read 1 on
image write 2 off
image slow-file 3 on
image bad-file 4 on
image cd 5 on
DEV="$DEV -blockdev driver=throttle,node-name=slow,read-only=on,throttle-group=limit,file=slow-file"
DEV="$DEV -blockdev driver=blkdebug,node-name=bad,read-only=on,image=bad-file"
DEV="$DEV,inject-error.0.event=none,inject-error.0.iotype=read"
DEV="$DEV,inject-error.0.sector=100,inject-error.0.errno=5"
lun 0 BOTREAD drive=read,serial=SN0001
lun 1 BOTWRITE drive=write
DEV="$DEV -device scsi-cd,bus=bot.0,lun=2,vendor=UDI-X,product=BOTCD,ver=1.0,drive=cd"
lun 3 BOTBAD drive=bad
for n in 4 5 6 7 8 9 10 11 12 13 14; do
  image small$n $((20 + n)) on
  lun $n BOTSMALL$n drive=small$n
done
lun 15 BOTSLOW drive=slow
DRIVE=drive.py
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

# Sectors 64 to 2623 of disk 2 are written. Keep in step with ../usb-uas/disks.h.
prepare() {
  for n in 1 2 3; do disk $n 4096; done
  for n in 4 5; do disk $n; done
  for n in 24 25 26 27 28 29 30 31 32 33 34; do disk $n 64; done
  # one wrong byte that the guest must find
  [ "$VARIANT" != corrupt ] ||
    printf '\377' | dd of="$RUN/disk1.img" bs=1 seek=$((1234 * 512 + 300)) conv=notrunc 2>/dev/null
  for n in 1 2 3 4 5 24 25 26 27; do keep "$RUN/disk$n.img"; done
}

verify() {
  bindings umass 1
  # the mapper has room for eight units: LUNs 0 to 7
  bindings scsimap 7
  bindings scsimap_cd 1
  bindings bot_pd 1
  want "^umass: ready, 16 luns, " "report of 16 LUNs"
  for n in 1 3 4 5 24 25 26 27; do unchanged "$RUN/disk$n.img"; done
  if [ "$VARIANT" = corrupt ]; then
    result 1
    want "^FAIL: bot read: LBA 1234 " "report of the corrupted sector"
    unchanged "$RUN/disk2.img"
    return
  fi
  cp "$RUN/disk2.img.orig" "$RUN/want.img"
  pattern 21 $((2560 * 512)) |
    dd of="$RUN/want.img" bs=512 seek=64 conv=notrunc iflag=fullblock 2>/dev/null
  if cmp "$RUN/want.img" "$RUN/disk2.img"; then
    echo "PASS: host: disk 2 has the written pattern in 2560 sectors and is unchanged elsewhere"
  else
    fail "disk 2 is not as written"
  fi
  count "^umass: device detached" 1 "unplugged device"
  result 14
}
