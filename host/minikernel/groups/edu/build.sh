# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv edu "$D/udi_edu/edu.c" -std=c90 -pedantic -Wextra -Dudi_init_info=edu_init_info
module "$D/udi_edu/udiprops.txt:edu_init_info"
gio_client edu
guest test.c "-I$D/udi_edu"
