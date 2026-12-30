# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

.PHONY: check check-rv64
check:
	MK_ARCH=x86_64 sh host/minikernel/build.sh
	MK_ARCH=x86_64 sh host/minikernel/run-qemu.sh all

check-rv64:
	MK_ARCH=rv64 sh host/minikernel/build.sh
	MK_ARCH=rv64 sh host/minikernel/run-qemu.sh all

-include tests/extra.mk
