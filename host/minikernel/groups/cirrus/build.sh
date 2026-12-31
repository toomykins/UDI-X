# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
meta display "-I$T/meta/display"
drv cirrus "$D/udi_cirrus/cirrus.c" -std=c90 -pedantic -Wextra "-I$T/meta/display" \
  -Dudi_init_info=cirrus_init_info -Dudi_pio_trans=cirrus_late_pio_trans
# late.c can hold up the driver's register scripts.
cc1 cirrus_late "$G/late.c" -std=c90 -Wextra
module "$D/udi_cirrus/udiprops.txt:cirrus_init_info"
guest client.c -std=c90 -Wextra "-I$T/meta/display" -Dudi_init_info=cirrusclient_init_info
module client.txt:cirrusclient_init_info
guest test.c -Wextra "-I$T/meta/display"
