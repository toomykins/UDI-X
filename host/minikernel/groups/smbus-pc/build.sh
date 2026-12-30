# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv i801 "$D/udi_i801/i801.c" -std=c90 -pedantic -Wextra -I$D/common/i2c -Dudi_init_info=i801_init_info
module "$D/udi_i801/udiprops.txt:i801_init_info"
gio_client i2c
guest test.c "-I$D/common/i2c"
