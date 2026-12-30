# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

.DEFAULT_GOAL := check

usbnet_groups := usb-net usb-rndis
usb_groups := usb usb-ehci usb-uhci usb-ohci $(usbnet_groups)
virtio_groups := viorng vioinput viotablet
partitions_groups := partitions gpt-backup
checks := check check-partitions check-sdcard check-usbnet check-usb check-nvme check-virtio
rv_checks := $(addsuffix -rv64,$(checks))

.PHONY: $(checks) $(rv_checks) kernel-x86_64 kernel-rv64
$(checks) kernel-x86_64: export MK_ARCH = x86_64
$(rv_checks) kernel-rv64: export MK_ARCH = rv64

check check-rv64: groups := all $(usb_groups) $(partitions_groups) sdcard nvme $(virtio_groups)
check-usb check-usb-rv64: groups := $(usb_groups)
check-usbnet check-usbnet-rv64: groups := $(usbnet_groups)
check-sdcard check-sdcard-rv64: groups := sdcard
check-partitions check-partitions-rv64: groups := $(partitions_groups)
check-nvme check-nvme-rv64: groups := nvme
check-virtio check-virtio-rv64: groups := virtio $(virtio_groups)

$(checks): kernel-x86_64
$(rv_checks): kernel-rv64
kernel-x86_64 kernel-rv64:
	sh host/minikernel/build.sh

$(checks) $(rv_checks):
	@set -e; for group in $(groups); do \
		sh host/minikernel/run-qemu.sh "$$group"; \
	done

-include tests/extra.mk
