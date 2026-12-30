# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv esp "$D/udi_esp/esp_pci.c $D/common/esp/esp.c" -std=c90 -pedantic -Wextra -Dudi_init_info=esp_init_info
module "$D/udi_esp/udiprops.txt:esp_init_info"
guest test.c "-I$T/mapper/common/disk"
