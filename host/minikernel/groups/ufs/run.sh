# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# A controller with five logical units: a read-only disk (0), a writable one (1),
# a slow one for the test client in pd.c (5), one with a bad sector (6) and a
# small one at the highest number (31). A second controller has one unit (2). It
# is four slots on, which gives both the same interrupt line. The test tells the
# units apart by size. Blocks have 4096 bytes, eight sectors of disk_image.py.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
HBA=ufs,id=hba,bus=$BUS,addr=5.0
# one controller alone that takes one request at a time
[ "$VARIANT" != single ] || HBA=$HBA,nutrs=1,nutmrs=1
DEV="-device $HBA"
for lu in 0=read 1=write 5=slow 6=bad 31=last; do
  DEV="$DEV -device ufs-lu,bus=hba,lun=${lu%=*},drive=${lu#*=}"
done
RAW=if=none,format=raw,file=$RUN
HBAS=1
if [ "$VARIANT" != single ]; then
  HBAS=2
  DEV="$DEV -device ufs,id=hbb,bus=$BUS,addr=9.0 -device ufs-lu,bus=hbb,lun=2,drive=other"
  DEV="$DEV -drive id=other,readonly=on,$RAW/disk6.img"
fi
DEV="$DEV -drive id=read,readonly=on,$RAW/disk1.img"
DEV="$DEV -drive id=write,$RAW/disk2.img"
DEV="$DEV -drive id=slow,throttling.iops-total=10,$RAW/disk3.img"
DEV="$DEV -drive id=last,readonly=on,$RAW/disk5.img"
DEV="$DEV -blockdev driver=blkdebug,node-name=bad,read-only=on,image.driver=file"
DEV="$DEV,image.read-only=on,image.filename=$RUN/disk4.img"
DEV="$DEV,inject-error.0.event=none,inject-error.0.iotype=read"
DEV="$DEV,inject-error.0.sector=100,inject-error.0.errno=5"
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

prepare() {
  disk 1 4096
  disk 2 6144
  disk 3 3072
  disk 4 2048
  disk 5 1024
  disk 6 1536
  # one wrong byte that the guest must find, in block 154
  [ "$VARIANT" != corrupt ] ||
    printf '\377' | dd of="$RUN/disk1.img" bs=1 seek=$((1234 * 512 + 300)) conv=notrunc 2>/dev/null
  for n in 1 2 3 4 5 6; do keep "$RUN/disk$n.img"; done
}

# written <disk> <seed> <first block> <blocks>: this and nothing else changed.
# Keep in step with test.c.
written() {
  cp "$RUN/disk$1.img.orig" "$RUN/want.img"
  pattern "$2" $(($4 * 4096)) |
    dd of="$RUN/want.img" bs=4096 seek="$3" conv=notrunc iflag=fullblock 2>/dev/null
  if cmp "$RUN/want.img" "$RUN/disk$1.img"; then
    echo "PASS: host: disk $1 has the written pattern in $4 blocks and is unchanged elsewhere"
  else
    fail "disk $1 is not as written"
  fi
}

verify() {
  bindings udi_ufs $HBAS
  bindings scsimap $((3 + HBAS))
  bindings ufs_pd 1
  for n in 1 4 5 6; do unchanged "$RUN/disk$n.img"; done
  case $VARIANT in
  corrupt)
    result 1
    want "^FAIL: ufs read: sector 1234 " "report of the corrupted sector"
    unchanged "$RUN/disk2.img"
    unchanged "$RUN/disk3.img"
    return ;;
  single)
    result 6
    written 2 21 8 500
    unchanged "$RUN/disk3.img"
    want "^udi_ufs: version [34]\.[0-9], 1 request slots\$" "single request slot"
    count "^udi_ufs: out of service: it keeps all request slots\$" 1 "failures"
    count "^udi_ufs: bind failed: it keeps all request slots\$" 2 "refusals by the driver"
    count "^udi_ufs: switched off, but it keeps slots 00000001\$" 3 "lost slots at unbind"
    reject "^udi_ufs: .*, trying again\$" "use of a slot that is still occupied"
    want "^udi_ufs: unbound: [0-9]+ commands, 1 aborts, 0 resets, 1 lost slots, " \
      "driver unbind"
    return ;;
  esac
  result 15
  written 2 21 8 500
  written 3 22 300 16
  count "^udi_ufs: version [34]\.[0-9], 32 request slots\$" 6 "controllers with 32 slots, bound three times"
  count "^udi_ufs: controller reset\$" 3 "controller resets"
  reject "^udi_ufs: switched off, but" "lost slots at unbind"
  want "^udi_ufs: unbound: [0-9]+ commands, [1-9][0-9]* aborts, 3 resets, [1-9][0-9]* lost slots, [1-9][0-9]* interrupts\$" \
    "driver unbind"
}
