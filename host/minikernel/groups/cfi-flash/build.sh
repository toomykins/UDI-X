# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv cfiflash "$D/udi_cfiflash/cfiflash.c" -std=c90 -pedantic -Wextra "-I$T/meta/blk" "-I$T/meta/platform" -Dudi_init_info=cfiflash_init_info
module "$D/udi_cfiflash/udiprops.txt:cfiflash_init_info"
# The ordinary block client writes to the RAM disk only, as a boot may have
# disks of others. This one, for this group alone, writes to any: the flash
# belongs to the test.
guest "$HERE/mapper/blkmap_mk.c" "-I$T/meta/blk" -DBLKMAP_WRITES -Dmk_ramdisk_boot=cfi_may_write -Dudi_init_info=cfi_blkmap_init_info
module blkmap.txt:cfi_blkmap_init_info
guest test.c "-I$T/meta/blk"
