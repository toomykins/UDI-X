# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv sja1000 "$D/udi_sja1000/sja1000.c" -std=c90 -pedantic -Wextra "-I$D/common/can" -Dudi_init_info=sja1000_init_info
module "$D/udi_sja1000/udiprops.txt:sja1000_init_info"
gio_client can
guest test.c "-I$D/common/can"
