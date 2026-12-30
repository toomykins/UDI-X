# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# The audio interface is in the ordinary image. The shared audio client serves
# one stream at a time and cannot start two at once, so this group has its own.
AUDIO="-I$T/meta/audio -DUDI_X_AUDIO_VERSION=0x091"
drv es1370 "$D/udi_es1370/es1370.c" -std=c90 -pedantic -Wextra "-I$T/meta/audio" \
  -Dudi_init_info=es1370_init_info
module "$D/udi_es1370/udiprops.txt:es1370_init_info"
guest client.c -std=c90 $AUDIO -Dudi_init_info=es1370client_init_info
module client.txt:es1370client_init_info
guest test.c $AUDIO
