# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv nvdimm "$D/udi_nvdimm/nvdimm.c $D/udi_nvdimm/nfit.c" -std=c90 -pedantic -Wextra "-I$T/meta/blk" \
  -Dudi_init_info=nvdimm_init_info -Dudi_pio_trans=slow_pio_trans
# slow.c can hold up the driver's transaction lists or let one fail.
cc1 nvdimm_slow "$G/slow.c" -std=c90 -Wextra
module "$D/udi_nvdimm/udiprops.txt:nvdimm_init_info"
# The shared block client writes to RAM disks only and has one request.
guest pmblk.c -std=c90 "-I$T/meta/blk" -Dudi_init_info=pmblk_init_info
module pmblk.txt:pmblk_init_info
# firmware.c does what a host with ACPI would do. table.c calls the driver's
# table code directly, with tables that QEMU does not make.
guest "test.c table.c" "-I$T/meta/blk" "-I$D/udi_nvdimm"
guest firmware.c "-I$T/mapper/common/platform"
guest "$D/udi_nvdimm/nfit.c"
