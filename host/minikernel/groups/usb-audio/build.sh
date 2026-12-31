# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
# The interfaces and the test client's code are in the ordinary image.
drv uaudio "$D/udi_uaudio/uaudio.c" -std=c90 -pedantic -Wextra "-I$T/meta/audio" \
  "-I$T/meta/usbdi" -Dudi_init_info=uaudio_init_info
module "$D/udi_uaudio/udiprops.txt:uaudio_init_info"
module audiomap.txt:audiomap_init_info
guest test.c
