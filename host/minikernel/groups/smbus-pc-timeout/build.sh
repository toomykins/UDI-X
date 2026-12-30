# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv i801hasty "$D/udi_i801/i801.c" -std=c90 -pedantic -Wextra -I$D/common/i2c -Dudi_init_info=i801hasty_init_info -DI801_TIMEOUT_MS=1
module "$D/udi_i801/udiprops.txt:i801hasty_init_info"
gio_client i2c
guest test.c "-I$D/common/i2c"
