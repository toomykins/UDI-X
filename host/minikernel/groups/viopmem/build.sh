# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv viopmem "$VIO/virtio.c $D/udi_viopmem/viopmem.c" -std=c90 -pedantic -Wextra -I$VIO \
  -Dudi_init_info=viopmem_init_info
module "$D/udi_viopmem/udiprops.txt:viopmem_init_info"
gio_client pmem
guest test.c "-I$D/udi_viopmem"
