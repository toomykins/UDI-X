# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# udi_em is in every image. The ordinary NIC mapper is built again, with the
# control and statistics requests that the vmxnet3 group adds to it, and
# replaces the other one in this group's boots.
guest test.c "-I$HERE/groups/vmxnet3"
guest "$HERE/mapper/netmap_mk.c" "-I$HERE/groups/vmxnet3" "-I$T/mapper/common/net" -Wno-sign-compare \
  -Dudi_init_info=em_netmap_init_info -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 \
  -DNSRMAP_GIO_TX_CLIENT_IDX=4 -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 -DNSRMAP_GIO_META=2 \
  -DNSRMAP_TX_REG_IDX=1 -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 -DTX_TIMER_REMV=1
module "$HERE/mapper/net.txt:em_netmap_init_info"
