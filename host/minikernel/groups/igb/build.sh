# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The test NIC gets a client that can do more than the ordinary mapper. It has
# to be loaded before the driver, whose children are bound at once.
guest nsr.c -std=c90 -pedantic -Wextra -Dudi_init_info=igbnsr_init_info
module nsr.txt:igbnsr_init_info
drv igb "$D/udi_igb/igb.c" -std=c90 -pedantic -Wextra -Dudi_init_info=igb_init_info
module "$D/udi_igb/udiprops.txt:igb_init_info"
guest test.c "-I$D/udi_igb"
