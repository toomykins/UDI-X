# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

# host/qtest/README.md. GROUP=NAME selects one of tests/qtest/, PART=K/N every Nth.
.PHONY: check-qtest check-qtest-faults
check-qtest:
	python3 -B host/qtest/run.py $(if $(PART),$(call part_of,$(or $(GROUP),$(qtest_tests))),$(GROUP))

check-qtest-faults:
	python3 -B host/qtest/run.py --faults $(GROUP)

# host/microkit/README.md. Only these two need the Microkit SDK (MICROKIT_SDK=DIR).
.PHONY: check-microkit check-microkit-faults
check-microkit:
	python3 -B host/microkit/run.py $(GROUP)

check-microkit-faults:
	python3 -B host/microkit/run.py --faults $(GROUP)

# host/kit/README.md. check-kit-N boots the example kernel at stage N.
kit_parts := 1 2 3 4 5 6 traffic mistakes replaced adapter template guide build faults
.PHONY: check-kit $(addprefix check-kit-,$(kit_parts) cost)
check-kit:
	python3 -B host/kit/test/run.py $(kit_parts)

$(addprefix check-kit-,$(kit_parts) cost): check-kit-%:
	python3 -B host/kit/test/run.py --show --output build/kit/$* $*

.PHONY: drivers inventory components usb-models mock demo source
drivers:
	python3 -B tools/driver_matrix.py --check
	sh tests/meta-check.sh
	UDI_VARIANTS=1 sh tests/freestanding.sh x86_64 i686

inventory:
	python3 -B tools/driver_matrix.py

components:
	sh tests/components.sh

usb-models:
	sh tests/models/usb/check.sh

mock:
	sh tests/linux-vfio/run-mock.sh

demo:
	python3 -I tools/export_source.py demo

source:
	python3 -B tools/driver_matrix.py --check
	python3 -I tools/export_source.py full

# host/minikernel/groups/fwfb/README.md: a USB drive for a PC with UEFI. Nothing
# here writes to a device.
.PHONY: fwfb-usb check-fwfb-usb
fwfb_usb := build/fwfb-usb.img
fwfb-usb:
	MK_ONLY=fwfb sh host/minikernel/build.sh
	python3 -I host/minikernel/uefi_image.py grub build/minikernel/mk+fwfb.bin $(fwfb_usb) \
	  auto group=fwfb variant=usb
	@echo "built $(fwfb_usb)"

check-fwfb-usb: fwfb-usb
	FWFB_IMAGE=$(CURDIR)/$(fwfb_usb) MK_ONLY=fwfb sh host/minikernel/run-qemu.sh fwfb.usb

# host/portcmp/README.md. Compares ports with their originals, which are not in
# this tree: status 77 says that they are not there.
.PHONY: check-portcmp check-portcmp-mutants
check-portcmp:
	@for port in $(notdir $(patsubst %/port.py,%,$(wildcard tests/portcmp/*/port.py))); do \
		python3 -B host/portcmp/portcmp.py $$port || [ $$? = 77 ] || exit 1; done

check-portcmp-mutants:
	@for port in $(notdir $(patsubst %/port.py,%,$(wildcard tests/portcmp/*/port.py))); do \
		python3 -B host/portcmp/portcmp.py $$port --mutants || [ $$? = 77 ] || exit 1; done
