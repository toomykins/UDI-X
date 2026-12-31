# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv vioballoon "$VIO/virtio.c $D/udi_vioballoon/vioballoon.c" -std=c90 -pedantic -Wextra "-I$VIO" \
  -Dudi_init_info=vioballoon_init_info
module "$D/udi_vioballoon/udiprops.txt:vioballoon_init_info"
gio_client balloon
guest test.c "-I$D/udi_vioballoon"
