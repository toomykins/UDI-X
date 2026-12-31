# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv uftdi "$D/udi_uftdi/uftdi.c" -std=c90 -pedantic -Wextra -I$T/meta/usbdi -I$T/meta/serial \
  -Dudi_init_info=uftdi_init_info
module "$D/udi_uftdi/udiprops.txt:uftdi_init_info"
guest test.c "-I$T/meta/serial"
