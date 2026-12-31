# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The short selection, which GitHub runs for each push to main and each pull
# request. This file alone decides what is in it: the general boots, about one
# driver of each class, some boots with a fault that must be noticed, a few
# qtest tests from different processor families, and the kit's stages. It is no
# replacement for make check, check-rv64, check-arm64, check-qtest and check-kit.
#
# Aim at five minutes for each target on four processors, with the build.
# A name that is not in the tree stops make.

# On all three guests. NAME is a drop-in group, NAME.VARIANT one of its variants.
short_groups := edu edu.narrow \
                pvscsi esp.dc390 lsi53c8xx.badimage ufs ahci-cf sr \
                vmxnet3 tulip ne2k.corrupt \
                uhci usb-bot usb-uas usb-hid uftdi uccid usb-audio \
                cirrus bochs-vga ramfb fwfb \
                es1370 hda-codecs uart16550-multi can-sja1000 i6300esb.reset \
                fwcfg acpi-erst pvpanic ivshmem testdevs \
                virtio-transitional vioserial-ports virtio-balloon virtio-crypto \
                vio9p viomultitouch

short_x86_64 := $(general_x86_64) $(short_groups) fwfb.uefi qxl \
                ata-isa fdc.noirq isa-uart parport sb16 pcspk vmmouse.pc \
                hpet i8237 isa-dma ib700.reset smbus-pc ipmi-ssif applesmc.pc \
                tpm-crb nvdimm viopmem cxlmem.switch vioiommu
short_rv64 := $(general_rv64) $(short_groups) \
              plat-ns16550 plat-tpm goldfish-rtc.deaf syscon-power cfi-flash \
              virtio-mmio vioiommu-mmio
short_arm64 := $(general_arm64) $(short_groups) fwfb.uefi \
               plat-pl011 plat-tpm pl031.deaf pl061 cfi-flash acpi-ged nvdimm \
               virtio-mmio vioiommu-mmio

# Directories of tests/qtest/. The first two lines are for Arm boards, the last
# for PCs, PowerPC, SPARC, m68k, MIPS, SH-4, Xtensa and OpenRISC.
short_qtest := pl011 sp804 sunxi-rtc sunxi-wdt pl061 \
               sunxi-mmc sun8i-emac i2c-eeprom spi-nor pl11x tpm \
               pci-hosts escc lance esp mcf-uart sh-scif open-eth

define short_check
missing := $(filter-out $(general_$1) $(drop_boots_$1:boot-$1-%=%),$(short_$1))
$$(if $$(missing),$$(error tests/short.mk: no boot '$$(firstword $$(missing))' for $1))
.PHONY: check-short$2
check-short$2: $(addprefix boot-$1-,$(short_$1))
endef
$(eval $(call short_check,x86_64,))
$(eval $(call short_check,rv64,-rv64))
$(eval $(call short_check,arm64,-arm64))

# The minikernel archive has no qtest tests. run.py too takes every directory.
qtest_tests := $(patsubst tests/qtest/%/,%,$(wildcard tests/qtest/*/))
ifneq ($(wildcard host/qtest/run.py),)
missing := $(filter-out $(qtest_tests),$(short_qtest))
$(if $(missing),$(error tests/short.mk: no test tests/qtest/$(firstword $(missing))))
.PHONY: check-short-qtest
check-short-qtest:
	python3 -B host/qtest/run.py $(short_qtest)
endif

# The kit: its example at each stage, a function that is missing, and interrupts.
# 64 bits only, as a 32-bit kernel needs gcc-multilib. It takes some ten seconds.
short_kit := 1 2 3 4 5 6 no_clock traffic_virtio_e1000_irq

ifneq ($(wildcard host/kit/test/run.py),)
.PHONY: check-short-kit
check-short-kit:
	python3 -B host/kit/test/run.py --bits 64 $(short_kit)
endif
