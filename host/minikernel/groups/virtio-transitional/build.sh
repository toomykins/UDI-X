# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The drivers and clients are in every image. Only the test is new.
guest test.c "-I$T/mapper/common/disk"
