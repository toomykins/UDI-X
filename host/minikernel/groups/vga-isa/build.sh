# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The driver is in the ordinary image as bochsfb. The client and most checks
# are those of groups/bochs-vga.
cc1 map_screen "$HERE/groups/bochs-vga/screenmap.c" -std=c90 -Wextra "-I$HERE/mapper" \
  "-I$T/meta/display" -Dudi_init_info=screenmap_init_info
module "$HERE/groups/bochs-vga/screenmap.txt:screenmap_init_info"
guest test.c "-I$T/meta/display" "-I$HERE/groups/bochs-vga"
