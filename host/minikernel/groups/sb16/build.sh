# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# The audio interface and its test client are in the ordinary image.
drv sb16 "$D/udi_sb16/sb16.c $D/common/isadma/isadma.c" -std=c90 -pedantic -Wextra \
  "-I$D/common/isadma" "-I$T/meta/audio" -Dudi_init_info=sb16_init_info
module "$D/udi_sb16/udiprops.txt:sb16_init_info"
guest test.c
