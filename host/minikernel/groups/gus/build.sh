# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# The audio interface and its test client are in the ordinary image.
drv gus "$D/udi_gus/gus.c $D/common/pcmring/pcmring.c $D/common/isadma/isadma.c" \
  -std=c90 -pedantic -Wextra "-I$D/common/isadma" "-I$D/common/pcmring" "-I$T/meta/audio" \
  -Dudi_init_info=gus_init_info
module "$D/udi_gus/udiprops.txt:gus_init_info"
guest "test.c $HERE/groups/common/pcm_test.c" "-I$HERE/groups/common"
