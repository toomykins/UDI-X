# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The driver with busy.c around it, in place of the ordinary one.
drv erst-busy "$G/busy.c" -std=c90 -pedantic -Wextra "-I$D/udi_erst" "-I$G" -Dudi_init_info=erst_busy_init_info
module "$D/udi_erst/udiprops.txt:erst_busy_init_info"
gio_client erst
cc1 erst_hold "$G/hold.c" -std=c90 -pedantic -Wextra
guest test.c "-I$D/udi_erst"
