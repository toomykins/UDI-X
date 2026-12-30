# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# The client comes first: a unit gets the best driver of those already loaded.
guest pd.c -std=c90 -Dudi_init_info=mptsas_pd_init_info
module pd.txt:mptsas_pd_init_info
drv mptsas "$D/udi_mptsas/mptsas.c" -std=c90 -pedantic -Wextra -Dudi_init_info=mptsas_init_info
module "$D/udi_mptsas/udiprops.txt:mptsas_init_info"
guest test.c "-I$T/mapper/common/disk"
