# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The driver is in an extension of C90, as upstream wrote it.
NE="$R/third_party/acess2/UDI/drivers/net_ne2000"
COMMON="$HERE/groups/tulip"
drv ne2000 "$NE/ne2000_core.c $NE/ne2000_rx.c $NE/ne2000_tx.c" -std=gnu89 "-I$NE" \
  -Dudi_init_info=ne2000_init_info
module "$NE/udiprops.txt:ne2000_init_info"
# This boot's copy of the network mapper: see ../tulip/nicctl.c. The defines are
# those of map_netmap.
module "$HERE/mapper/net.txt:ne2kisanet_init_info"
guest "$COMMON/nicctl.c" "-I$T/mapper/common/net" -Wno-sign-compare -DNICCTL_INIT=ne2kisanet_init_info \
  -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 \
  -DNSRMAP_GIO_TX_CLIENT_IDX=4 -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 -DNSRMAP_GIO_META=2 \
  -DNSRMAP_TX_REG_IDX=1 -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 -DTX_TIMER_REMV=1
guest "$COMMON/nictest.c" "-I$COMMON"
NE2K="$HERE/groups/ne2k"
guest "test.c $NE2K/chiptest.c" "-I$NE2K -I$COMMON"
