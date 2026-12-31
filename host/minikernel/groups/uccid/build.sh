# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv uccid "$D/udi_uccid/uccid.c" -std=c90 -pedantic -Wextra -I$T/meta/usbdi \
  -Dudi_init_info=uccid_init_info
module "$D/udi_uccid/udiprops.txt:uccid_init_info"
gio_client ccid
guest test.c "-I$D/udi_uccid"
