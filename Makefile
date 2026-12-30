# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

.DEFAULT_GOAL := check

usbnet_groups := usb-net usb-rndis
usb_groups := usb usb-ehci usb-uhci usb-ohci $(usbnet_groups)
virtio_groups := viorng vioinput viotablet vioscsi vioserial viogpu
scsi_errors := vioscsi-nodisk vioscsi-badimage
partitions_groups := partitions gpt-backup
display_groups := bochs viogpu
serial_groups := uart vioserial
common_groups := all $(usb_groups) $(partitions_groups) sdcard ramdisk nvme \
                 bochs hda uart $(virtio_groups)
pc_groups := ata pc

.PHONY: kernel-x86_64 kernel-rv64 kernel-arm64
kernel-x86_64 kernel-rv64 kernel-arm64:
	MK_ARCH=$(@:kernel-%=%) sh host/minikernel/build.sh

# Give each boot one target so overlapping checks can run under make -j
# without two QEMU processes sharing a log or disk image.
define kernel_checks
.PHONY: check$2 check-usb$2 check-usbnet$2 check-sdcard$2 check-partitions$2 \
        check-ramdisk$2 check-nvme$2 check-virtio$2 check-vioscsi-errors$2 \
        check-display$2 check-hda$2 check-serial$2
check$2: $(addprefix boot-$1-,$(common_groups) $3)
check-usb$2: $(addprefix boot-$1-,$(usb_groups))
check-usbnet$2: $(addprefix boot-$1-,$(usbnet_groups))
check-sdcard$2: boot-$1-sdcard
check-ramdisk$2: boot-$1-ramdisk
check-partitions$2: $(addprefix boot-$1-,$(partitions_groups))
check-nvme$2: boot-$1-nvme
check-virtio$2: boot-$1-virtio $(addprefix boot-$1-,$(virtio_groups))
check-vioscsi-errors$2: $(addprefix boot-$1-,$(scsi_errors))
check-display$2: $(addprefix boot-$1-,$(display_groups))
check-hda$2: boot-$1-hda
check-serial$2: $(addprefix boot-$1-,$(serial_groups))

.PHONY: $(addprefix boot-$1-,virtio $(common_groups) $(scsi_errors) $3)
$(addprefix boot-$1-,virtio $(common_groups) $(scsi_errors) $3): kernel-$1
	MK_ARCH=$1 sh host/minikernel/run-qemu.sh $$(@:boot-$1-%=%)
endef

$(eval $(call kernel_checks,x86_64,,$(pc_groups)))
$(eval $(call kernel_checks,rv64,-rv64))
$(eval $(call kernel_checks,arm64,-arm64))

.PHONY: check-ata check-pc
check-ata: boot-x86_64-ata
check-pc: boot-x86_64-pc

-include tests/extra.mk
