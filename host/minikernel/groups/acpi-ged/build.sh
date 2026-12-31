# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv ged "$D/udi_ged/ged.c" -std=c90 -pedantic -Wextra "-I$T/meta/platform" -Dudi_init_info=ged_init_info
module "$D/udi_ged/udiprops.txt:ged_init_info"
gio_client ged power
guest test.c "-I$D/udi_ged -I$D/udi_syscon_power"
