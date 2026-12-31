# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv pcmisc "$D/udi_pcmisc/pcmisc.c $D/common/gio/gio_children.c" -std=c90 -pedantic -Wextra \
  "-I$D/common/gio" "-I$D/udi_syscon_power" -Dudi_init_info=pcmisc_init_info
module "$D/udi_pcmisc/udiprops.txt:pcmisc_init_info"
gio_client debugcon power a20
guest test.c "-I$D/udi_pcmisc" "-I$D/udi_syscon_power"
