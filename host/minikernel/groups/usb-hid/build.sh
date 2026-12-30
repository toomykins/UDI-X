# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The USB stack, udi_uhid and the input client are in every image.
guest test.c "-I$T/meta/input"
