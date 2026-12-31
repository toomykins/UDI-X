# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# ramfb is a client of udi_fwcfg. The display client and the drawing code are
# those of groups/bochs-vga.
drv fwcfg "$D/udi_fwcfg/fwcfg.c $D/common/gio/gio_children.c" -std=c90 -pedantic -Wextra \
  -Dudi_init_info=fwcfg_init_info
module "$D/udi_fwcfg/udiprops.txt:fwcfg_init_info"
drv ramfb "$D/udi_ramfb/ramfb.c" -std=c90 -pedantic -Wextra "-I$T/meta/display" \
  -Dudi_init_info=ramfb_init_info
module "$D/udi_ramfb/udiprops.txt:ramfb_init_info"
cc1 map_screen "$HERE/groups/bochs-vga/screenmap.c" -std=c90 -Wextra "-I$HERE/mapper" \
  "-I$T/meta/display" -Dudi_init_info=screenmap_init_info
module "$HERE/groups/bochs-vga/screenmap.txt:screenmap_init_info"
guest "test.c agent.c firmware.c" "-I$T/meta/display" "-I$HERE/groups/bochs-vga"
