# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv opl2 "$D/udi_opl2/opl2.c $D/common/gio/gio_children.c" -std=c90 -pedantic -Wextra \
  -Dudi_init_info=opl2_init_info
module "$D/udi_opl2/udiprops.txt:opl2_init_info"
gio_client opl2
guest test.c "-I$D/udi_opl2"
