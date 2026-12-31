# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
guest test.c "-I$T/mapper/common/disk" -DSCSIMAP_ARM -DSCSIMAP_PASSTHRU
