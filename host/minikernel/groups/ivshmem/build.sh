# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv ivshmem "$D/udi_ivshmem/ivshmem.c" -std=c90 -pedantic -Wextra -Dudi_init_info=ivshmem_init_info
module "$D/udi_ivshmem/udiprops.txt:ivshmem_init_info"
gio_client ivshmem
guest test.c "-I$D/udi_ivshmem"
