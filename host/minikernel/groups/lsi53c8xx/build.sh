# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv lsi53c8xx "$D/udi_lsi53c8xx/lsi53c8xx.c $D/udi_lsi53c8xx/script.c" -std=c90 -pedantic -Wextra \
  -Dudi_init_info=lsi53c8xx_init_info
# The client comes first: the adapter's disks are bound as soon as it is loaded.
guest rawmap.c "-I$HERE/mapper" -std=c90 -Dudi_init_info=lsiraw_init_info
module rawmap.txt:lsiraw_init_info
module "$D/udi_lsi53c8xx/udiprops.txt:lsi53c8xx_init_info"
guest test.c "-I$T/mapper/common/disk"
