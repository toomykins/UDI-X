# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# One UAS device with a read-only disk (LUN 0), a writable one (1), a slow one
# for the test client in pd.c (2), one with a bad sector (5) and a CD (100).
# QEMU's device wants bulk streams at SuperSpeed, so it is on a port of the
# xHCI controller that has high speed only. drive.py uses port 1, which has both.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
HC=qemu-xhci,id=hc,bus=$BUS,p2=6,p3=1 PORT=3
[ "$VARIANT" != ehci ] || HC=ich9-usb-ehci1,id=hc,bus=$BUS PORT=2

# lun <LUN> <product> <options>
lun() { DEV="$DEV -device scsi-hd,bus=uas.0,lun=$1,vendor=UDI-X,product=$2,ver=1.0,$3"; }
# image <node> <disk number> <read-only>
image() {
  DEV="$DEV -blockdev driver=file,node-name=$1,read-only=$3,filename=$RUN/disk$2.img"
}
DEV="-device $HC -device usb-uas,id=uas,bus=hc.0,port=$PORT"
DEV="$DEV -object throttle-group,id=limit,x-iops-total=10"
image read 1 on
image write 2 off
image slow-file 3 on
image bad-file 4 on
image cd 5 on
image super 6 on
DEV="$DEV -blockdev driver=throttle,node-name=slow,read-only=on,throttle-group=limit,file=slow-file"
DEV="$DEV -blockdev driver=blkdebug,node-name=bad,read-only=on,image=bad-file"
DEV="$DEV,inject-error.0.event=none,inject-error.0.iotype=read"
DEV="$DEV,inject-error.0.sector=100,inject-error.0.errno=5"
lun 0 UASREAD drive=read,serial=SN0001
lun 1 UASWRITE drive=write
lun 2 UASSLOW drive=slow
lun 5 UASBAD drive=bad
DEV="$DEV -device scsi-cd,bus=uas.0,lun=100,vendor=UDI-X,product=UASCD,ver=1.0,drive=cd"
DRIVE=drive.py
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

# Sectors 64 to 2623 of disk 2 are written. Keep in step with test.c.
prepare() {
  disk 1 4096
  disk 2 4096
  disk 3 4096
  for n in 4 5 6; do disk $n; done
  # one wrong byte that the guest must find
  [ "$VARIANT" != corrupt ] ||
    printf '\377' | dd of="$RUN/disk1.img" bs=1 seek=$((1234 * 512 + 300)) conv=notrunc 2>/dev/null
  for n in 1 2 3 4 5 6; do keep "$RUN/disk$n.img"; done
}

verify() {
  bindings udi_uas 1
  bindings udi_umass 0
  bindings scsimap 3
  bindings scsimap_cd 1
  bindings uas_pd 1
  for n in 1 3 4 5 6; do unchanged "$RUN/disk$n.img"; done
  if [ "$VARIANT" = corrupt ]; then
    result 1
    want "^FAIL: uas read: LBA 1234 " "report of the corrupted sector"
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
  count "^udi_uas: unplugged\$" 2 "unplugged devices"
  reject "^udi_uas: out of service" "device out of service"
  if [ "$VARIANT" = ehci ]; then
    result 18
  else
    count "^udi_uas: not bound: SuperSpeed " 1 "refusal at SuperSpeed"
    result 19
  fi
  want "^udi_uas: unbound: [0-9]+ commands, 1[2-6] at a time, [1-9][0-9]* aborts, 6 resets\$" \
    "end of the unplugged device"
  want "^udi_uas: unbound: [0-9]+ commands, 12 at a time, ([5-9]|1[0-2]) aborts, 0 resets\$" \
    "driver unbind with commands aborted"
}
