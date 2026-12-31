# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# The audio interface and its test client are in the ordinary image.
drv cs4231 "$D/udi_cs4231/cs4231.c $D/common/pcmring/pcmring.c $D/common/isadma/isadma.c" \
  -std=c90 -pedantic -Wextra "-I$D/common/isadma" "-I$D/common/pcmring" "-I$T/meta/audio" \
  -Dudi_init_info=cs4231_init_info
module "$D/udi_cs4231/udiprops.txt:cs4231_init_info"
guest "test.c $HERE/groups/common/pcm_test.c" "-I$HERE/groups/common -I$D/udi_cs4231"
