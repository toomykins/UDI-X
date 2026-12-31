# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
meta display "-I$T/meta/display"
drv qxl "$D/udi_qxl/qxl.c" -std=c90 -pedantic -Wextra "-I$T/meta/display" \
  -Dudi_init_info=qxl_init_info
module "$D/udi_qxl/udiprops.txt:qxl_init_info"
guest client.c -std=c90 -Wextra "-I$T/meta/display" -Dudi_init_info=qxlclient_init_info
module client.txt:qxlclient_init_info
guest test.c -Wextra "-I$T/meta/display" "-I$D/udi_qxl"
