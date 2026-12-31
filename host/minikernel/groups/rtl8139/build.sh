# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# late.c can hold up the driver's register scripts.
drv rtl8139 "$D/udi_rtl8139/rtl8139.c" -std=c90 -pedantic -Wextra -Dudi_init_info=rtl8139_init_info \
  -Dudi_pio_trans=late_pio_trans
cc1 rtl8139_late "$G/late.c" -std=c90 -Wextra
module "$D/udi_rtl8139/udiprops.txt:rtl8139_init_info"
# This boot's copy of the network mapper can also send control requests. The
# manifest is the ordinary one. The defines are those of map_netmap.
module "$HERE/mapper/net.txt:rtlnet_init_info"
guest rtlnet.c "-I$T/mapper/common/net" -Wno-sign-compare \
  -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 \
  -DNSRMAP_GIO_TX_CLIENT_IDX=4 -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 -DNSRMAP_GIO_META=2 \
  -DNSRMAP_TX_REG_IDX=1 -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 -DTX_TIMER_REMV=1
guest test.c
