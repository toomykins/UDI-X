# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv parport "$D/udi_parport/parport.c" -std=c90 -pedantic -Wextra -Dudi_init_info=parport_init_info
module "$D/udi_parport/udiprops.txt:parport_init_info"
gio_client parport
guest test.c "-I$D/udi_parport"
