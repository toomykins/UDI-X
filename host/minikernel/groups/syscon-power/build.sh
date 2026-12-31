# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv syscon_power "$D/udi_syscon_power/power.c" -std=c90 -pedantic -Wextra "-I$T/meta/platform" -Dudi_init_info=syscon_power_init_info
module "$D/udi_syscon_power/udiprops.txt:syscon_power_init_info"
gio_client power
guest test.c "-I$D/udi_syscon_power"
