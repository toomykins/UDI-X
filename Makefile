# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

.PHONY: check check-rv64 check-usb check-usb-rv64
check check-usb: export MK_ARCH = x86_64
check-rv64 check-usb-rv64: export MK_ARCH = rv64

check check-rv64 check-usb check-usb-rv64:
	sh host/minikernel/build.sh
	$(if $(filter check check-rv64,$@),sh host/minikernel/run-qemu.sh all)
	sh host/minikernel/run-qemu.sh usb
	sh host/minikernel/run-qemu.sh usb-ehci
	sh host/minikernel/run-qemu.sh usb-uhci

-include tests/extra.mk
