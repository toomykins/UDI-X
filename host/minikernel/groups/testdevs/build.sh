# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv qtestdev "$D/udi_qtestdev/qtestdev.c" -std=c90 -pedantic -Wextra -Dudi_init_info=qtestdev_init_info
module "$D/udi_qtestdev/udiprops.txt:qtestdev_init_info"
gio_client pci-testdev
guest test.c "-I$D/udi_qtestdev"
