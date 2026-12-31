# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv hpet "$D/udi_hpet/hpet.c" -std=c90 -pedantic -Wextra -Dudi_init_info=hpet_init_info
module "$D/udi_hpet/udiprops.txt:hpet_init_info"
gio_client timer
guest test.c "-I$D/udi_hpet" "-I$D/common/timer"
