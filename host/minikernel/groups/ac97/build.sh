# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# The audio interface and its test client are in the ordinary image.
drv ac97 "$D/udi_ac97/ac97.c $D/common/ac97/ac97_codec.c" -std=c90 -pedantic -Wextra \
  "-I$T/meta/audio" "-I$D/common/ac97" \
  -Dudi_init_info=ac97_init_info
module "$D/udi_ac97/udiprops.txt:ac97_init_info"
guest test.c
