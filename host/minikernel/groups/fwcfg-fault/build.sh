# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The driver with late.c around it, in place of the ordinary one.
drv fwcfg-late "$G/late.c $D/common/gio/gio_children.c" -std=c90 -pedantic -Wextra "-I$D/udi_fwcfg" \
  "-I$G" -Dudi_init_info=fwcfg_late_init_info
module "$D/udi_fwcfg/udiprops.txt:fwcfg_late_init_info"
gio_client fw_cfg vmcoreinfo vmgenid
cc1 fwcfg_hold "$G/hold.c" -std=c90 -pedantic -Wextra
guest test.c "-I$D/udi_fwcfg"
