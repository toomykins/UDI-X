# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv umtp "$D/udi_umtp/umtp.c" -std=c90 -pedantic -Wextra -I$T/meta/usbdi \
  -Dudi_init_info=umtp_init_info
module "$D/udi_umtp/udiprops.txt:umtp_init_info"
gio_client mtp
guest test.c "-I$D/udi_umtp"
