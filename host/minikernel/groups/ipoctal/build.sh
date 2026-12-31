# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv ipoctal "$D/udi_ipoctal/ipoctal.c" -std=c90 -pedantic -Wextra "-I$T/meta/serial" -Dudi_init_info=ipoctal_init_info
module "$D/udi_ipoctal/udiprops.txt:ipoctal_init_info"
meta serial
guest octmap.c -std=c90 "-I$T/meta/serial" -Dudi_init_info=octmap_init_info
module octmap.txt:octmap_init_info
guest test.c "-I$T/meta/serial"
