# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
module portmap.txt:portmap_init_info
guest test.c "-I$T/meta/serial"
guest portmap.c "-I$T/meta/serial" -Dudi_init_info=portmap_init_info
