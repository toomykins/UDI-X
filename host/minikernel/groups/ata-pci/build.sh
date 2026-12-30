# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The ordinary driver refuses writes. This build of the same sources allows
# them, for scratch images, and gives up on a command after 2 s.
drv ata_rw "$D/udi_ata/ata.c $D/common/sat/sat.c" -std=c90 -pedantic -Wextra "-I$D/common/sat" \
  -Dudi_init_info=ata_rw_init_info -DATA_ALLOW_WRITES -DATA_MAX_TIMEOUT_MS=2000
module "$D/udi_ata/udiprops.txt:ata_rw_init_info"
guest test.c "-I$T/mapper/common/disk"
