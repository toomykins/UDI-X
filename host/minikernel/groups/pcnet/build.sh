# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
PCNET="$D/udi_pcnet/pcnet.c $D/udi_pcnet/lance.c"
# The driver with the descriptors of a LANCE, for one of the slots. It is loaded first and
# takes that one.
drv pcnet16 "$PCNET" -std=c90 -pedantic -Wextra -Dudi_init_info=pcnet16_init_info -DPCNET_LANCE_STYLE
module pcnet16.txt:pcnet16_init_info
drv pcnet "$PCNET" -std=c90 -pedantic -Wextra -Dudi_init_info=pcnet_init_info
module "$D/udi_pcnet/udiprops.txt:pcnet_init_info"
# The shared network client with control requests. It replaces the ordinary one.
guest nsr.c "-I$T/mapper/common/net" -Wno-unused-parameter -Wno-sign-compare -Dudi_init_info=pcnet_nsr_init_info \
  -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 \
  -DNSRMAP_GIO_TX_CLIENT_IDX=4 -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 -DNSRMAP_GIO_META=2 \
  -DNSRMAP_TX_REG_IDX=1 -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 -DTX_TIMER_REMV=1
module "$HERE/mapper/net.txt:pcnet_nsr_init_info"
guest test.c
