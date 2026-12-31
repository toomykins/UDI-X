# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv ipmi "$D/udi_ipmi/ipmi.c $D/udi_ipmi/kcs.c $D/udi_ipmi/bt.c" \
  -std=c90 -pedantic -Wextra -Dudi_init_info=ipmi_init_info
module "$D/udi_ipmi/udiprops.txt:ipmi_init_info"
gio_client ipmi
guest "test.c $HERE/groups/common/ipmi_test.c" "-I$D/udi_ipmi -I$HERE/groups/common"
