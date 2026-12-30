# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
guest "$HERE/groups/virtio-transitional/test.c" "-I$T/mapper/common/disk" -DVIRTIO_PCIE
