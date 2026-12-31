# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
meta wdt
mapper wdt "-I$T/meta/wdt"
drv ib700 "$D/udi_ib700/ib700.c" -std=c90 -pedantic -Wextra "-I$T/meta/wdt" \
  -Dudi_init_info=ib700_init_info
module "$D/udi_ib700/udiprops.txt:ib700_init_info"
guest test.c "-I$T/meta/wdt"
