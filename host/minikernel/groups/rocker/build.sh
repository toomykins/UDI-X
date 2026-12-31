# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv rocker "$D/udi_rocker/rocker.c" -std=c90 -pedantic -Wextra -Dudi_init_info=rocker_init_info
module "$D/udi_rocker/udiprops.txt:rocker_init_info"
guest test.c "-I$D/udi_rocker"
# The ordinary NIC mapper, for up to 64 NICs and built with netmap.c from here,
# which adds control and statistics requests. It replaces the other one in this
# group's boots.
guest "$HERE/mapper/netmap_mk.c" "-I$T/mapper/common/net" -Wno-sign-compare -DMAX_NICS=64 \
  -Dudi_init_info=rocker_netmap_init_info -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 \
  -DNSRMAP_GIO_TX_CLIENT_IDX=4 -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 -DNSRMAP_GIO_META=2 \
  -DNSRMAP_TX_REG_IDX=1 -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 -DTX_TIMER_REMV=1
module "$HERE/mapper/net.txt:rocker_netmap_init_info"
