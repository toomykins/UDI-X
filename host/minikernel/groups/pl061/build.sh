# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv pl061 "$D/udi_pl061/pl061.c" -std=c90 -pedantic -Wextra "-I$T/meta/platform" -Dudi_init_info=pl061_init_info
module "$D/udi_pl061/udiprops.txt:pl061_init_info"
gio_client gpio
guest test.c "-I$D/udi_pl061 -I$D/common/gpio"
