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
general_x86_64 := $(common_groups) $(pc_groups)
general_rv64 := $(common_groups)
general_arm64 := $(common_groups)

# PART=K/N makes check, check-rv64, check-arm64 and check-qtest take every Nth
# boot or test, from the Kth on. Parts 1/N to N/N are together the whole check,
# also on N machines: the sorted list does not depend on the file system.
ifdef PART
part := $(shell echo '$(PART)' | awk -F/ '/^[1-9][0-9]*\/[1-9][0-9]*$$/ && $$1 + 0 <= $$2 + 0 { print $$1, $$2 }')
$(if $(part),,$(error PART=$(PART) is not K/N with K from 1 to N, such as 1/4))
part_of = $(or $(shell printf '%s\n' $(sort $1) | awk -v k=$(word 1,$(part)) -v n=$(word 2,$(part)) \
            'NR % n == k % n'),$(error PART=$(PART): fewer than $(word 2,$(part)) boots or tests))
$(info Only part $(PART) of check, check-rv64, check-arm64 or check-qtest)
else
part_of = $1
endif

.PHONY: kernel-x86_64 kernel-rv64 kernel-arm64
kernel-x86_64 kernel-rv64 kernel-arm64:
	MK_ARCH=$(@:kernel-%=%) sh host/minikernel/build.sh

# Give each boot one target so overlapping checks can run under make -j
# without two QEMU processes sharing a log or disk image.
define kernel_checks
.PHONY: check-usb$2 check-usbnet$2 check-sdcard$2 check-partitions$2 \
        check-ramdisk$2 check-nvme$2 check-virtio$2 check-vioscsi-errors$2 \
        check-display$2 check-hda$2 check-serial$2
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

.PHONY: $(addprefix boot-$1-,virtio $(general_$1) $(scsi_errors))
$(addprefix boot-$1-,virtio $(general_$1) $(scsi_errors)): kernel-$1
	MK_ARCH=$1 sh host/minikernel/run-qemu.sh $$(@:boot-$1-%=%)
endef

$(eval $(call kernel_checks,x86_64,))
$(eval $(call kernel_checks,rv64,-rv64))
$(eval $(call kernel_checks,arm64,-arm64))

.PHONY: check-ata check-pc
check-ata: boot-x86_64-ata
check-pc: boot-x86_64-pc

# Drop-in groups. Each joins check, and has check-NAME, from its coverage file
# (host/minikernel/groups/README.md).
drop_files := $(wildcard host/minikernel/groups/*/coverage)
taken := $(filter virtio em ahci group qtest short short-qtest $(general_x86_64) \
           $(scsi_errors),$(drop_files:host/minikernel/groups/%/coverage=%))
$(if $(taken),$(error host/minikernel/groups/$(firstword $(taken)): the name is taken))
$(foreach rule,$(shell awk -f host/minikernel/groups.awk /dev/null $(drop_files)),\
  $(eval $(subst ~, ,$(rule))))

# Every boot of an architecture, or the part that PART names
define whole_check
.PHONY: check$2
check$2: $(call part_of,$(addprefix boot-$1-,$(general_$1)) $(drop_boots_$1))
endef
$(eval $(call whole_check,x86_64,))
$(eval $(call whole_check,rv64,-rv64))
$(eval $(call whole_check,arm64,-arm64))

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

include tests/short.mk
-include tests/extra.mk
