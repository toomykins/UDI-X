# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

# Read by ../../build.sh, which explains the helpers.
SDDF="-I$R/third_party/sddf/include -I$HERE/mapper -I$KIT/include"
VIO=$R/drivers/virtio
VIOBLK=$R/drivers/udi_vioblk
program timer "$HERE/timer.c"
program client "$G/client.c $LOOP" $SDDF

cc disk meta_scsi "$T/meta/scsi/udi_scsi.c" -Dudi_meta_info=udi_scsi_meta_info -DUDI_SCSI_VERSION=0x101
# The driver decides whether a disk can be written, not smap_disk.c. PASSTHRU gives us
# the two SCSI commands that ask for that and for the serial number.
SMAP="-I$T/mapper/common/disk -DSCSIMAP_WRITABLE -DSCSIMAP_PASSTHRU"
cc disk smap "$HERE/mapper/smap.c" -std=c90 $SMAP -Dudi_init_info=scsimap_init_info
cc disk blk_sddf "$HERE/mapper/blk_sddf.c" -std=gnu99 -Wextra $SMAP $SDDF '-DBLK_DRIVER="vioblk"'
driver disk vioblk "$VIO/virtio.c $VIOBLK/vioblk.c $VIOBLK/vioblk_scsi.c" "-I$VIO" "-I$VIOBLK"
environment disk "$T/meta/scsi/udiprops.txt:udi_scsi_meta_info" \
  "$R/host/minikernel/mapper/scsi.txt:scsimap_init_info" \
  "$VIOBLK/udiprops.txt:vioblk_init_info"
twin disk rodisk
