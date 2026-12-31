# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
meta rtc
mapper rtc "-I$T/meta/rtc"
drv pl031 "$D/udi_pl031/pl031.c $D/common/countrtc/countrtc.c" -std=c90 -pedantic -Wextra "-I$T/meta/rtc" \
  -Dudi_init_info=pl031_init_info
module "$D/udi_pl031/udiprops.txt:pl031_init_info"
guest "test.c $HERE/groups/common/clock_test.c $HERE/groups/common/clock_power.c" "-I$HERE/groups/common"
