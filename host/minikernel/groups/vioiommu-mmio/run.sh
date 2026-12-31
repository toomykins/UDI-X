# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The endpoints are PCI cards here too. The IOMMU itself sits in a virtio-MMIO
# slot, and gets the modern registers, the only ones that exist for it.
DEV="-global virtio-mmio.force-legacy=off -device virtio-iommu-device,primary-bus=pcie.0"
DEV="$DEV -device edu,bus=pcie.0,addr=5.0,dma_mask=0xffffffffffffffff"
DEV="$DEV -device edu,bus=pcie.0,addr=6.0,dma_mask=0xffffffffffffffff"
DEV="$DEV -D trace.log"
for t in attach detach map unmap set_config report_fault device_reset; do
  DEV="$DEV -trace virtio_iommu_$t"
done
DRIVE=../vioiommu/drive.py

verify() {
  bindings vioiommu 1
  bindings giomap 1
  count "^plat virtio_mmio@.* virtio 23\$" 1 "virtio-MMIO slots with an IOMMU"
  want "^vioiommu: virtio-mmio version 2 \(modern\)" "modern virtio-MMIO device"
  result 12
  want "^PASS: iommu translation.* [1-9][0-9]* interrupts" "request interrupt"
  count "^vioiommu: 8 requests finished without an interrupt\$" 1 "requests rescued by the timer"
  want "^vioiommu: unbind with 3 requests in the device\$" "unbind during requests"
}
