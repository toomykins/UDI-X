# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The defines are the compile_options of the driver's udiprops.txt.
SHRK="$T/driver/shrkudi"
drv shrkudi "$SHRK/shrkudi.c" -std=c90 -pedantic -Wextra -Wno-unused-parameter \
  "-I$SHRK" -Dudi_init_info=shrkudi_init_info \
  -DSHRK_NIC_META=1 -DSHRK_GIO_META=2 -DSHRK_BUS_META=3 -DSHRK_RX_REGION=1
module "$SHRK/udiprops.txt:shrkudi_init_info"
# This boot's copy of the network mapper can also send control requests. The
# manifest is the ordinary one. The defines are those of map_netmap.
module "$HERE/mapper/net.txt:tulipnet_init_info"
guest nicctl.c "-I$T/mapper/common/net" -Wno-sign-compare -DNICCTL_INIT=tulipnet_init_info \
  -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 \
  -DNSRMAP_GIO_TX_CLIENT_IDX=4 -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 -DNSRMAP_GIO_META=2 \
  -DNSRMAP_TX_REG_IDX=1 -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 -DTX_TIMER_REMV=1
guest nictest.c
guest test.c
