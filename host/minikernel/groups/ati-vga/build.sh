# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
meta display "-I$T/meta/display"
drv ati "$D/udi_ati/ati.c" -std=c90 -pedantic -Wextra "-I$T/meta/display" \
  -Dudi_init_info=ati_init_info
module "$D/udi_ati/udiprops.txt:ati_init_info"
guest client.c -std=c90 -Wextra "-I$T/meta/display" -Dudi_init_info=aticlient_init_info
module client.txt:aticlient_init_info
guest test.c -Wextra "-I$T/meta/display"
