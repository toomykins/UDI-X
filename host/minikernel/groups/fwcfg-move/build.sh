# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv fwcfg "$D/udi_fwcfg/fwcfg.c $D/common/gio/gio_children.c" -std=c90 -pedantic -Wextra \
  -Dudi_init_info=fwcfg_init_info
module "$D/udi_fwcfg/udiprops.txt:fwcfg_init_info"
gio_client fw_cfg vmcoreinfo vmgenid
guest "$HERE/groups/fwcfg/test.c" "-I$D/udi_fwcfg" -DMOVE
