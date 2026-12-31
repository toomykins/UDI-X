# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The driver is in every image. Here it also gets the multiport manifest.
module "$D/udi_uart16550/pci-multi.txt:uart16550_init_info"
cc1 map_ports "$HERE/groups/uart16550-multi/portsmap.c" -std=c90 -Wextra "-I$HERE/mapper" \
  "-I$T/meta/serial" -Dudi_init_info=portsmap_init_info
module portsmap.txt:portsmap_init_info
guest test.c "-I$T/meta/serial"
