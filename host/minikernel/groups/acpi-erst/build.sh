# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv erst "$D/udi_erst/erst.c" -std=c90 -pedantic -Wextra -Dudi_init_info=erst_init_info
module "$D/udi_erst/udiprops.txt:erst_init_info"
gio_client erst
guest test.c "-I$D/udi_erst"
