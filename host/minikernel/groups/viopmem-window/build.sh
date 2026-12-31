# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv viopmem_window "$VIO/virtio.c $D/udi_viopmem/viopmem.c" -std=c90 -pedantic -Wextra -I$VIO \
  -DVIOPMEM_WINDOW_REGSET=0 -Dudi_init_info=viopmem_window_init_info
module "$D/udi_viopmem/window.txt:viopmem_window_init_info"
gio_client pmem
guest test.c "-I$D/udi_viopmem"
