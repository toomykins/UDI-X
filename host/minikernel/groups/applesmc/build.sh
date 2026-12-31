# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv applesmc "$D/udi_applesmc/applesmc.c" \
  -std=c90 -pedantic -Wextra -Dudi_init_info=applesmc_init_info
module "$D/udi_applesmc/udiprops.txt:applesmc_init_info"
gio_client applesmc
guest test.c "-I$D/udi_applesmc"
