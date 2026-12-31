# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The driver, with fault.c between it and PIO. It uses a quarter of the mailbox, so
# that lists can be longer than what it reads.
drv cxlmem-faults "$D/udi_cxlmem/cxlmem.c $D/common/gio/gio_children.c $D/common/gio/gio_events.c" \
  -std=c90 -pedantic -Wextra -Dudi_init_info=cxlmem_faults_init_info \
  -Dudi_pio_trans=fault_pio_trans -Dudi_pio_map=fault_pio_map -DPAYLOAD_MAX=512
cc1 cxlmem_fault "$G/fault.c" -std=c90 -Wextra
module "$D/udi_cxlmem/udiprops.txt:cxlmem_faults_init_info"
gio_client cxlmem
guest "test.c $HERE/groups/common/cxl_test.c" "-I$HERE/groups/common" "-I$D/udi_cxlmem"
