# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv pcspk "$D/udi_pcspk/pcspk.c" -std=c90 -pedantic -Wextra -Dudi_init_info=pcspk_init_info
module "$D/udi_pcspk/udiprops.txt:pcspk_init_info"
gio_client pcspk
guest test.c "-I$D/udi_pcspk"
