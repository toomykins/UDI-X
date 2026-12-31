# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# A bulk-only device with a CD (LUN 0) and a disk (LUN 1). QEMU would let the
# guest write to the disk. The ordinary udi_umass must not.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
DEV="-device qemu-xhci,id=hc,bus=$BUS -device usb-bot,id=bot,bus=hc.0,port=1"
DEV="$DEV -drive if=none,id=cd,readonly=on,format=raw,file=$RUN/disk1.img"
DEV="$DEV -drive if=none,id=disk,format=raw,file=$RUN/disk2.img"
DEV="$DEV -device scsi-cd,bus=bot.0,lun=0,drive=cd -device scsi-hd,bus=bot.0,lun=1,drive=disk"

prepare() {
  for n in 1 2; do disk $n 256; keep "$RUN/disk$n.img"; done
}

verify() {
  bindings umass 1
  bindings scsimap 1
  bindings scsimap_cd 1
  want "^umass: ready, 2 luns, read-only\$" "read-only driver"
  want "^umass: lun 0: refused opcode 0x1b: read-only\$" "refusal for the CD"
  count "^umass: lun 1: refused opcode 0x(2a|42|51): read-only\$" 3 "refusals for the disk"
  for n in 1 2; do unchanged "$RUN/disk$n.img"; done
  result 4
}
