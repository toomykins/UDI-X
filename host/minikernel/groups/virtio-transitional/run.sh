# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# All five devices at once in slots of the root bus. Two of them share an
# interrupt line on every machine. ../virtio-pcie has the slots of a PCIe port.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
place() { echo "bus=$BUS,addr=$((4 + $1))"; }
KIND=transitional
case $VARIANT in non-transitional|legacy-only) KIND=$VARIANT ;; esac
. "$G/common.sh"
devices
DRIVE=drive.py
[ "$VARIANT" != corrupt ] || GUEST_FAILS=5

verify() {
  case $VARIANT in
    legacy-only)
      result 2
      for d in vioblk:1001 vionet:1000 viorng:1005 vioscsi:1004 vioserial:1003; do
        want "^${d%:*}: 1af4:${d#*:} is a legacy-only virtio device " "refusal by ${d%:*}"
      done
      unchanged "$RUN/disk9.img"
      python3 -I "$HERE/disk_image.py" make "$RUN/disk1.img.orig" 1 $BLK
      unchanged "$RUN/disk1.img" ;;
    corrupt)
      result 1
      want "^FAIL: serial: byte 3000 " "report of the wrong serial byte"
      want "^FAIL: blk: .* bad block 1000\$" "report of the bad sector on virtio-blk"
      want "^FAIL: scsi: .* bad block 2000\$" "report of the bad sector on virtio-scsi"
      want "^FAIL: rng: byte 5000 " "report of the wrong entropy byte"
      want "^FAIL: net: no ARP reply" "report of the missing gateway" ;;
    faults)
      result 5
      for d in vioblk vionet viorng vioscsi vioserial; do
        want "^$d: queue [0-9]+: device returned bad id [0-9]+\$" "$d noticing a stray answer"
        want "^$d: device needs a reset \(status 0x4f\)\$" "$d noticing DEVICE_NEEDS_RESET"
      done
      unchanged "$RUN/disk9.img"
      python3 -I "$HERE/disk_image.py" make "$RUN/disk1.img.orig" 1 $BLK
      unchanged "$RUN/disk1.img" ;;
    *)
      result 16
      verify_all ;;
  esac
}
