# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# The audio interface and its test client are in the ordinary image.
drv ac97 "$D/udi_ac97/ac97.c" -std=c90 -pedantic -Wextra "-I$T/meta/audio" \
  -Dudi_init_info=ac97_init_info
module "$D/udi_ac97/udiprops.txt:ac97_init_info"
guest test.c
