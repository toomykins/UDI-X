# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv vmsvga "$D/udi_vmsvga/svga.c" -std=c90 -pedantic -Wextra "-I$T/meta/display" \
  -Dudi_init_info=vmsvga_init_info
module "$D/udi_vmsvga/udiprops.txt:vmsvga_init_info"
guest client.c -std=c90 -Wextra "-I$T/meta/display" -Dudi_init_info=svgaclient_init_info
module client.txt:svgaclient_init_info
guest test.c "-I$T/meta/display"
