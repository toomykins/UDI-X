# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
meta wdt
mapper wdt "-I$T/meta/wdt"
drv i6300esb "$D/udi_i6300esb/i6300esb.c" -std=c90 -pedantic -Wextra "-I$T/meta/wdt" \
  -Dudi_init_info=i6300esb_init_info
module "$D/udi_i6300esb/udiprops.txt:i6300esb_init_info"
guest test.c "-I$T/meta/wdt"
