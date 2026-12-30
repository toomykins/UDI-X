# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The driver is in the ordinary image, with its manifest for PCI cards. This
# one has the PC's port.
module "$D/udi_uart16550/udiprops.txt:uart16550_init_info"
guest "test.c $HERE/groups/common/port_test.c" "-I$HERE/groups/common -I$T/meta/serial"
