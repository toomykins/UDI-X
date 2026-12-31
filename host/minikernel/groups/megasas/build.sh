# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

# A udi_scsi client that shows each request's status, with a queue. It has to
# be loaded before the driver: disks go to the best client there is by then.
guest xscsi.c -std=c90 -Wextra -Dudi_init_info=xscsi_init_info
module xscsi.txt:xscsi_init_info
drv megasas "$D/udi_megasas/megasas.c" -std=c90 -pedantic -Wextra -Dudi_init_info=megasas_init_info
module "$D/udi_megasas/udiprops.txt:megasas_init_info"
# The build that never writes. Variant "readonly" runs it instead.
drv megasas_ro "$D/udi_megasas/megasas.c" -std=c90 -pedantic -Wextra -Dudi_init_info=megasas_ro_init_info -DMEGASAS_READ_ONLY
guest test.c "-I$T/mapper/common/disk"
