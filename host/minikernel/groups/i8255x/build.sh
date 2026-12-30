# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv i8255x "$D/udi_i8255x/i8255x.c" -std=c90 -pedantic -Wextra -Dudi_init_info=i8255x_init_info
module "$D/udi_i8255x/udiprops.txt:i8255x_init_info"
# The shared NIC client with the control operations added, in place of it.
guest nicctl.c -I$T/mapper/common/net \
  -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 -DNSRMAP_GIO_TX_CLIENT_IDX=4 \
  -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 -DNSRMAP_GIO_META=2 -DNSRMAP_TX_REG_IDX=1 \
  -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 -DTX_TIMER_REMV=1 -Wno-sign-compare
module "$HERE/mapper/net.txt:nicctl_init_info"
guest test.c
