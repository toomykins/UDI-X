# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The client for several ports is that of uart16550-multi.
drv pl011 "$D/udi_pl011/pl011.c" -std=c90 -pedantic -Wextra "-I$T/meta/serial" -Dudi_init_info=pl011_init_info
module "$D/udi_pl011/udiprops.txt:pl011_init_info"
cc1 map_ports "$HERE/groups/uart16550-multi/portsmap.c" -std=c90 -Wextra "-I$HERE/mapper" \
  "-I$T/meta/serial" -Dudi_init_info=portsmap_init_info
module "$HERE/groups/uart16550-multi/portsmap.txt:portsmap_init_info"
guest test.c "-I$T/meta/serial" "-I$HERE/groups/uart16550-multi"
