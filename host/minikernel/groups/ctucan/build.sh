# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv ctucan "$D/udi_ctucan/ctucan.c $D/udi_ctucan/timing.c" -std=c90 -pedantic -Wextra "-I$D/common/can" -Dudi_init_info=ctucan_init_info
module "$D/udi_ctucan/udiprops.txt:ctucan_init_info"
# the other end in the variant sja1000, built as in the group can-sja1000
drv sja1000 "$D/udi_sja1000/sja1000.c" -std=c90 -pedantic -Wextra "-I$D/common/can" -Dudi_init_info=sja1000_init_info
module "$D/udi_sja1000/udiprops.txt:sja1000_init_info"
gio_client can
guest "test.c $D/udi_ctucan/timing.c" "-I$D/udi_ctucan -I$D/common/can"
