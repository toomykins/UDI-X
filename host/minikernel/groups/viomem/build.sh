# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv viomem "$VIO/virtio.c $D/udi_viomem/viomem.c" -std=c90 -pedantic -Wextra "-I$VIO" \
  -Dudi_init_info=viomem_init_info
module "$D/udi_viomem/udiprops.txt:viomem_init_info"
gio_client memory
guest test.c "-I$D/udi_viomem"
