# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv fdc "$D/udi_fdc/fdc.c $D/common/isadma/isadma.c" -std=c90 -pedantic -Wextra "-I$D/common/isadma" \
  "-I$T/meta/blk" -Dudi_init_info=fdc_init_info
module "$D/udi_fdc/udiprops.txt:fdc_init_info"
meta blk "-I$T/meta/blk" -DUDI_X_BLK_VERSION=0x091
guest fdmap.c -std=c90 "-I$T/meta/blk" -Dudi_init_info=fdmap_init_info
module fdmap.txt:fdmap_init_info
guest test.c "-I$T/meta/blk"
