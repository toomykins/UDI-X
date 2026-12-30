# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv pvpanic "$D/udi_pvpanic/pvpanic.c" -std=c90 -pedantic -Wextra -Dudi_init_info=pvpanic_init_info
module "$D/udi_pvpanic/udiprops.txt:pvpanic_init_info"
gio_client pvpanic
guest test.c "-I$D/udi_pvpanic"
