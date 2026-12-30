# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The driver is in the ordinary image. The shared input client does not take
# touch screens and forgets slots and frames, so the group has its own.
guest mtmap.c -std=c90 -I$T/meta/input -Dudi_init_info=mtmap_init_info
module mtmap.txt:mtmap_init_info
guest test.c
