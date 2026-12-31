# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv i8237 "$D/udi_i8237/i8237.c" -std=c90 -pedantic -Wextra -Dudi_init_info=i8237_init_info
module "$D/udi_i8237/udiprops.txt:i8237_init_info"
gio_client isadma
guest test.c "-I$D/udi_i8237"
