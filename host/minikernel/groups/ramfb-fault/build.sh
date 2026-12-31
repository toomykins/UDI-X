# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# udi_ramfb as in ../ramfb, on the udi_fwcfg of ../fwcfg-fault, whose device can
# be late or fail.
F="$HERE/groups/fwcfg-fault"
drv fwcfg-late "$F/late.c $D/common/gio/gio_children.c" -std=c90 -pedantic -Wextra "-I$D/udi_fwcfg" \
  "-I$F" -Dudi_init_info=fwcfg_late_init_info
module "$D/udi_fwcfg/udiprops.txt:fwcfg_late_init_info"
cc1 fwcfg_hold "$F/hold.c" -std=c90 -pedantic -Wextra
drv ramfb "$D/udi_ramfb/ramfb.c" -std=c90 -pedantic -Wextra "-I$T/meta/display" \
  -Dudi_init_info=ramfb_init_info
module "$D/udi_ramfb/udiprops.txt:ramfb_init_info"
cc1 map_screen "$HERE/groups/bochs-vga/screenmap.c" -std=c90 -Wextra "-I$HERE/mapper" \
  "-I$T/meta/display" -Dudi_init_info=screenmap_init_info
module "$HERE/groups/bochs-vga/screenmap.txt:screenmap_init_info"
guest "test.c $HERE/groups/ramfb/agent.c" "-I$T/meta/display" "-I$HERE/groups/bochs-vga" \
  "-I$HERE/groups/ramfb" "-I$F"
