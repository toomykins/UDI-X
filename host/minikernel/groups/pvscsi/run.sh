# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# One adapter with a read-only disk (target 0), a writable one (1), a slow one
# for the test client in pd.c (5), one with a bad sector (6) and a CD (63).
# "plug" waits for drive.py.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
HBA=pvscsi,id=hba,bus=$BUS
# An adapter without hot-plug messages, with the older IDs and as a
# conventional PCI device.
[ "$VARIANT" != old ] ||
  HBA=$HBA,use_msg=0,x-old-pci-configuration=on,x-disable-pcie=on

# hd <target> <product> <options>
hd() { DEV="$DEV -device scsi-hd,bus=hba.0,scsi-id=$1,vendor=UDI-X,product=$2,ver=1.0,$3"; }
DEV="-device $HBA"
hd 0 PVREAD drive=read,serial=PV0001
hd 1 PVWRITE drive=write
hd 5 PVSLOW drive=slow
hd 6 PVBAD drive=bad
DEV="$DEV -device scsi-cd,bus=hba.0,scsi-id=63,vendor=UDI-X,product=PVCD,ver=1.0,drive=cd"
RAW=if=none,format=raw,file=$RUN
DEV="$DEV -drive id=read,readonly=on,$RAW/disk1.img"
DEV="$DEV -drive id=write,$RAW/disk2.img"
DEV="$DEV -drive id=slow,readonly=on,throttling.iops-total=10,$RAW/disk3.img"
DEV="$DEV -drive id=cd,readonly=on,$RAW/disk5.img"
DEV="$DEV -blockdev driver=blkdebug,node-name=bad,read-only=on,image.driver=file"
DEV="$DEV,image.read-only=on,image.filename=$RUN/disk4.img"
DEV="$DEV,inject-error.0.event=none,inject-error.0.iotype=read"
DEV="$DEV,inject-error.0.sector=100,inject-error.0.errno=5"
DEV="$DEV -blockdev driver=file,node-name=plug,read-only=on,filename=$RUN/disk6.img"
DRIVE=drive.py
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

# Sectors 64 to 2623 of disk 2 are written. Keep in step with test.c.
prepare() {
  disk 1 4096
  disk 2 4096
  for n in 3 4 5 6; do disk $n; done
  # one wrong byte that the guest must find
  [ "$VARIANT" != corrupt ] ||
    printf '\377' | dd of="$RUN/disk1.img" bs=1 seek=$((1234 * 512 + 300)) conv=notrunc 2>/dev/null
  for n in 1 2 3 4 5 6; do keep "$RUN/disk$n.img"; done
}

verify() {
  bindings udi_pvscsi 1
  bindings scsimap 3
  bindings scsimap_cd 1
  bindings pvscsi_pd 1
  for n in 1 3 4 5 6; do unchanged "$RUN/disk$n.img"; done
  if [ "$VARIANT" = corrupt ]; then
    result 1
    want "^FAIL: pvscsi read: LBA 1234 " "report of the corrupted sector"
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
  if [ "$VARIANT" = old ]; then
    want "^udi_pvscsi: no hot-plug messages\$" "report of the missing message ring"
  else
    count "^udi_pvscsi: target 9 removed\$" 2 "removals"
  fi
  result 16
  count "^udi_pvscsi: adapter reset\$" 1 "adapter resets"
  want "^udi_pvscsi: unbound: [0-9]+ commands, [1-9][0-9]* aborts, 1 resets, [1-9][0-9]* interrupts\$" \
    "driver unbind"
}
