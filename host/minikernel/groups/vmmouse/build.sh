# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv vmmouse "$D/udi_vmmouse/vmmouse.c" -std=c90 -pedantic -Wextra -I$D/common/regcall -I$T/meta/input \
  -Dudi_init_info=vmmouse_init_info
module "$D/udi_vmmouse/udiprops.txt:vmmouse_init_info"
# The client that logs batches and can keep control blocks. In this boot the
# ordinary client takes the PS/2 devices only, so that the two do not compete.
guest "$HERE/groups/viomultitouch/mtmap.c" -std=c90 -I$HERE/groups/viomultitouch -I$T/meta/input \
  -DMT_LOG=300 -Dudi_init_info=vmmap_init_info
module vmmap.txt:vmmap_init_info
module ps2.txt:inputmap_init_info
guest "test.c $HERE/groups/common/clock_power.c" -I$HERE/groups/viomultitouch -DMT_LOG=300
