# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv cxlmem "$D/udi_cxlmem/cxlmem.c $D/common/gio/gio_children.c $D/common/gio/gio_events.c" \
  -std=c90 -pedantic -Wextra -Dudi_init_info=cxlmem_init_info
module "$D/udi_cxlmem/udiprops.txt:cxlmem_init_info"
gio_client cxlmem cxlswitch
guest "test.c $HERE/groups/common/cxl_test.c" "-I$HERE/groups/common" "-I$D/udi_cxlmem"
