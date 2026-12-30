# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv pl011 "$D/udi_pl011/pl011.c" -std=c90 -pedantic -Wextra "-I$T/meta/serial" -Dudi_init_info=pl011_init_info
module "$D/udi_pl011/udiprops.txt:pl011_init_info"
guest "test.c $HERE/groups/common/port_test.c" "-I$HERE/groups/common -I$T/meta/serial"
