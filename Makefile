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

# Drop-in groups. Each joins check, and has check-NAME, from its coverage file
# (host/minikernel/groups/README.md).
drop_files := $(wildcard host/minikernel/groups/*/coverage)
taken := $(filter virtio em ahci group qtest $(common_groups) \
           $(scsi_errors) $(pc_groups),$(drop_files:host/minikernel/groups/%/coverage=%))
$(if $(taken),$(error host/minikernel/groups/$(firstword $(taken)): the name is taken))
$(foreach rule,$(shell awk -f host/minikernel/groups.awk /dev/null $(drop_files)),\
  $(eval $(subst ~, ,$(rule))))

# make check-group GROUP=edu builds and boots one group with its variants.
# GROUP=edu.narrow boots that variant alone. Older groups work too, slower.
group := $(firstword $(subst ., ,$(GROUP)))
define group_checks
.PHONY: check-group$2 $(drop_boots_$1)
$(drop_boots_$1): kernel-$1
	MK_ARCH=$1 sh host/minikernel/run-qemu.sh $$(@:boot-$1-%=%)
check-group$2:
	@test -n "$(group)" || { echo "usage: make $$@ GROUP=NAME" >&2; exit 2; }
ifneq ($(filter host/minikernel/groups/$(group)/coverage,$(drop_files)),)
	MK_ARCH=$1 MK_ONLY=$(group) sh host/minikernel/build.sh
	set -e; for boot in $(if $(findstring .,$(GROUP)),$(GROUP),$(patsubst boot-$1-%,%,\
	    $(filter boot-$1-$(group) boot-$1-$(group).%,$(drop_boots_$1)))); do \
	  MK_ARCH=$1 MK_ONLY=$(group) sh host/minikernel/run-qemu.sh $$$$boot; done
else
	$$(MAKE) boot-$1-$(GROUP)
endif
endef
$(eval $(call group_checks,x86_64,))
$(eval $(call group_checks,rv64,-rv64))
$(eval $(call group_checks,arm64,-arm64))

-include tests/extra.mk
