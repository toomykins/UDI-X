# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
meta wdt
drv itco "$D/udi_itco/itco.c" -std=c90 -pedantic -Wextra "-I$T/meta/wdt" -Dudi_init_info=itco_init_info
module tcomap.txt:tcomap_init_info
module "$D/udi_itco/udiprops.txt:itco_init_info"
guest tcomap.c -std=c90 "-I$T/meta/wdt" -Dudi_init_info=tcomap_init_info
guest test.c "-I$T/meta/wdt"
