# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The display client and the drawing code are those of groups/bochs-vga, agent.c
# and firmware.c (QEMU's ramfb) those of groups/ramfb.
drv fwfb "$D/udi_fwfb/fwfb.c" -std=c90 -pedantic -Wextra "-I$T/meta/display" "-I$T/meta/platform" \
  -Dudi_init_info=fwfb_init_info
module "$D/udi_fwfb/udiprops.txt:fwfb_init_info"
cc1 map_screen "$HERE/groups/bochs-vga/screenmap.c" -std=c90 -Wextra "-I$HERE/mapper" \
  "-I$T/meta/display" -Dudi_init_info=screenmap_init_info
module "$HERE/groups/bochs-vga/screenmap.txt:screenmap_init_info"
guest "test.c device.c tree.c pc.c $HERE/groups/ramfb/agent.c $HERE/groups/ramfb/firmware.c" \
  "-I$T/meta/display" "-I$T/mapper/common/platform" "-I$HERE/groups/bochs-vga" "-I$HERE/groups/ramfb" "-I$D/udi_fwfb"
