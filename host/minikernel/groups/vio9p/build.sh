# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv vio9p "$VIO/virtio.c $D/udi_vio9p/vio9p.c" -std=c90 -pedantic -Wextra "-I$VIO" \
  -Dudi_init_info=vio9p_init_info
module "$D/udi_vio9p/udiprops.txt:vio9p_init_info"
gio_client 9p
guest "test.c p9.c" "-I$D/udi_vio9p"
