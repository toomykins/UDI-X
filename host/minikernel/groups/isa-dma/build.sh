# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
drv isaprobe "$G/probe.c $D/common/isadma/isadma.c" -std=c90 -pedantic -Wextra "-I$D/common/isadma" \
  -Dudi_init_info=isaprobe_init_info
module probe.txt:isaprobe_init_info
gio_client isaprobe
guest test.c
