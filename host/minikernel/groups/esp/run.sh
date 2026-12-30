# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Two adapters on one interrupt line. The first has all drives but one. The
# sizes, in sectors, and the pattern seeds are also in test.c.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
FIRST=am53c974 SECOND=dc390
if [ "$VARIANT" = dc390 ]; then FIRST=dc390 SECOND=am53c974; fi
DRIVE=drive.py

# drive <seed> <bus> <target> <lun> <scsi-hd|scsi-cd> <-drive options>
drive() {
  DEV="$DEV -drive if=none,id=d$1,$6"
  DEV="$DEV -device $5,drive=d$1,id=drive$1,bus=$2.0,scsi-id=$3,lun=$4,vendor=UDI-X,product=MKESP-$1,ver=1.0"
}
DEV="-device $FIRST,id=a,bus=$BUS,addr=5.0 -device $SECOND,id=b,bus=$BUS,addr=9.0"
drive 1 a 0 0 scsi-hd "format=raw,file=$RUN/disk1.img"
drive 2 a 1 0 scsi-hd "format=raw,file=$RUN/disk2.img,readonly=on"
drive 3 a 1 5 scsi-hd "format=raw,file=$RUN/disk3.img,readonly=on"
drive 4 a 3 0 scsi-cd "format=raw,file=$RUN/disk4.img,media=cdrom"
drive 5 a 4 0 scsi-hd "driver=raw,file.driver=blkdebug,file.config=$RUN/errors,file.image.driver=file,file.image.filename=$RUN/disk5.img,readonly=on"
drive 6 a 6 0 scsi-hd "format=raw,file=$RUN/disk6.img,readonly=on"
drive 7 b 2 0 scsi-hd "format=raw,file=$RUN/disk7.img,readonly=on"

prepare() {
  for d in "1 1600" "2 1201" "3 302" "4 804" "5 305" "6 406" "7 1207"; do
    pattern "${d% *}" $((${d#* } * 512)) > "$RUN/disk${d% *}.img"
  done
  # What the guest will have made of disk 1: a new pattern, but for the last
  # block.
  { pattern 21 $((1599 * 512)); tail -c 512 "$RUN/disk1.img"; } > "$RUN/want1.img"
  # Block 100 of disk 5 cannot be read.
  printf '[inject-error]\nevent = "read_aio"\nerrno = "5"\nsector = "100"\n' > "$RUN/errors"
  if [ "$VARIANT" = badimage ]; then
    # One wrong byte in block 700, to show that the guest looks at them all.
    printf '\377' | dd of="$RUN/disk2.img" bs=1 seek=$((700 * 512 + 77)) conv=notrunc 2>/dev/null
    GUEST_FAILS=1
  fi
  for d in 2 3 4 5 6 7; do keep "$RUN/disk$d.img"; done
}

verify() {
  bindings udi_esp 2
  bindings scsimap 6
  bindings scsimap_cd 1
  count "^udi_esp: Am53C974, chip ID 12\$" 2 "adapters with the ID of an Am53C974"
  for d in 2 3 4 5 6 7; do unchanged "$RUN/disk$d.img"; done
  if [ "$VARIANT" = badimage ]; then
    result 1
    want "^FAIL: esp disk 2: wrong byte 77 in block 700\$" "report of the wrong byte"
    return
  fi
  cmp "$RUN/want1.img" "$RUN/disk1.img" || fail "disk 1 is not what the guest wrote"
  if [ -z "$VARIANT" ]; then
    result 10
    count "^udi_esp: unit 30: timeout in state [45]\$" 1 "command timeout"
  else
    result 9
  fi
  # 0x0013 is UDI_STAT_TERMINATED, for a command on the bus and a waiting one.
  count "opcode 0x28 failed: status 0x0013/0x00" 2 "commands ended by the unbind"
  count "^udi_esp: unbound: [0-9]+ commands, [0-9]+ failed, [1-9][0-9]* interrupts" 2 "unbound adapters"
  reject "^udi_esp: .*(stray|chip error|DMA error|in state [0-3]\$|out of service)" "driver complaint"
}
