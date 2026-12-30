# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# groups/ata-pci/test.c, behind AHCI. The driver gives up on a command after
# 2 s, otherwise it is the ordinary one: it allows writes to QEMU's disks.
drv ahci_cf "$D/udi_ahci/ahci.c $D/common/sat/sat.c" -std=c90 -pedantic -Wextra \
  "-I$D/udi_ahci" "-I$D/common/sat" -Dudi_init_info=ahci_cf_init_info -DUDI_SCSI_VERSION=0x101 \
  -DUDI_PCI_VERSION=0x101 -DUDI_PHYSIO_VERSION=0x101 -DAHCI_MAX_TIMEOUT_MS=2000
module "$D/udi_ahci/udiprops.txt:ahci_cf_init_info"
guest "$HERE/groups/ata-pci/test.c" "-I$T/mapper/common/disk" '-DGROUP=\"ahci-cf\"' \
  '-DDRIVER=\"udi_ahci\"'
