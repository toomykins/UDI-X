# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Two adapters in slots 4 and 8, which share an interrupt line on all three
# machines. test.c has the same list of targets. Target 2 of the first adapter
# is left empty.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
RAW=if=none,format=raw,file=$RUN

# dev <kind> <bus> <target> <lun> <product> <drive> [drive options]
dev() {
  DEV="$DEV -device scsi-$1,id=$5,bus=$2.0,scsi-id=$3,lun=$4,vendor=UDI-X,product=$5,ver=1.0,drive=$6"
  [ -z "$7" ] || DEV="$DEV -drive id=$6,$7"
}
DEV="-device mptsas1068,id=first,bus=$BUS,addr=4.0"
DEV="$DEV -device mptsas1068,id=second,bus=$BUS,addr=8.0,msi=off,sas_address=0x5000c50000000100"
dev hd first 0 0 MPDISK d1 "$RAW/disk1.img"
dev hd first 1 0 MPLUN0 d2 "$RAW/disk2.img"
dev hd first 1 1 MPLUN1 d3 "readonly=on,$RAW/disk3.img"
dev cd first 3 0 MPCD d4 "readonly=on,$RAW/disk4.img"
DEV="$DEV -blockdev driver=blkdebug,node-name=d5,read-only=on,image.driver=file"
DEV="$DEV,image.read-only=on,image.filename=$RUN/disk5.img,inject-error.0.event=none"
DEV="$DEV,inject-error.0.iotype=read,inject-error.0.sector=100,inject-error.0.errno=5"
dev hd first 4 0 MPBAD d5
dev hd first 5 0 MPSLOW d6 "readonly=on,throttling.iops-total=2,throttling.iops-size=4096,$RAW/disk6.img"
dev hd first 6 0 MPPULL d7 "readonly=on,$RAW/disk7.img"
dev hd first 7 0 MPSTOCK d8 "readonly=on,$RAW/disk8.img"
dev hd second 2 0 MPSECOND d9 "readonly=on,$RAW/disk9.img"
DRIVE=drive.py
[ "$VARIANT" != badimage ] || GUEST_FAILS=1

prepare() {
  disk 1 8192
  for n in 2 3 4 5 6 7 8 9; do disk $n; done
  # one wrong byte that the guest must find
  [ "$VARIANT" != badimage ] ||
    printf '\377' | dd of="$RUN/disk1.img" bs=1 seek=$((4321 * 512 + 300)) conv=notrunc 2>/dev/null
  for n in 1 2 3 4 5 6 7 8 9; do keep "$RUN/disk$n.img"; done
}

verify() {
  bindings udi_mptsas 2
  bindings mptsas_pd 6
  bindings scsimap 2
  bindings scsimap_cd 1
  for n in 2 3 4 5 6 7 8 9; do unchanged "$RUN/disk$n.img"; done
  if [ "$VARIANT" = badimage ]; then
    result 1
    want "^FAIL: queued read: LBA .* bad block 4321\$" "report of the corrupted sector"
    unchanged "$RUN/disk1.img"
    return
  fi
  if [ "$VARIANT" = dead ]; then
    result 5
    want "^udi_mptsas: out of service: IOC does not get ready\$" "report of the dead adapter"
    # It could still write to them.
    want "^udi_mptsas: 67 DMA pages lost\$" "report of the memory given up"
    unchanged "$RUN/disk1.img"
    return
  fi
  # Blocks 1024 to 5119 of disk 1 are written: see test.c.
  cp "$RUN/disk1.img.orig" "$RUN/want.img"
  pattern 21 $((4096 * 512)) |
    dd of="$RUN/want.img" bs=512 seek=1024 conv=notrunc iflag=fullblock 2>/dev/null
  if cmp "$RUN/want.img" "$RUN/disk1.img"; then
    echo "PASS: host: disk 1 has the written pattern in 4096 blocks and is unchanged elsewhere"
  else
    fail "disk 1 is not as written"
  fi
  result 22
  want "^udi_mptsas: a command cannot be aborted\$" "report of the stuck abort"
  want "^udi_mptsas: IOC fault, doorbell 4" "report of the fault"
  count "^udi_mptsas: adapter reset\$" 2 "adapter resets"
  want "^udi_mptsas: unbound: [0-9]+ commands, [1-9][0-9]+ interrupts, .* 2 resets\$" \
    "unbind of the first adapter"
  want "^udi_mptsas: unbound: [0-9]+ commands, [1-9][0-9]+ interrupts, [0-9]+ late replies, 0 resets\$" \
    "unbind of the second adapter"
  # One interrupt can bring many replies, on a busy host above all. So do not ask
  # for a number of interrupts, but that they brought most of the replies.
  awk '/^udi_mptsas: unbound: .* late replies, 0 resets$/ { seen = 1; if ($7 * 4 > $3) late = 1 }
       END { exit !seen || late }' "$RUN/log" ||
    fail "the timer found more than a quarter of the second adapter's replies"
}
