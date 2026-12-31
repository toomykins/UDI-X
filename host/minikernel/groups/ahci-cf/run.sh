# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
. "$HERE/groups/ata-pci/media.sh"
DEV="-nodefaults $MEDIA -device ich9-ahci,id=sata,bus=$BUS,addr=5.0"
DEV="$DEV -device $CFDEV,bus=sata.0 -device ide-hd,id=disk0,drive=disk,bus=sata.1"
DEV="$DEV -device ide-cd,drive=cd,bus=sata.2"
# On the controller's interrupt line, for the check after the unbind.
DEV="$DEV -device edu,bus=$BUS,addr=9.0"
DRIVE=../ata-pci/drive.py

verify() {
  bindings udi_ahci 1
  bindings scsimap 2
  bindings scsimap_cd 1
  want "^ahci: unbound\$" "driver unbind"
  want "^ahci0: ATA \"QEMU MICRODRIVE\"" "CF card behind AHCI"
  unchanged "$RUN/cd.img"
  result 11
}
