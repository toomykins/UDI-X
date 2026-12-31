# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Two edu devices behind the IOMMU. No driver binds them: the test programs
# their DMA itself, with addresses of up to 64 bits.
case $ARCH.$VARIANT in x86_64.closed) ;; x86_64.*) MACHINE=q35 ;; esac
case $MACHINE in virt*|q35*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
MASK=0xffffffffffffffff BYPASS=on
case $VARIANT in
  closed) BYPASS=off ;;
  # The device under the IOMMU drops the upper address bits. Its data goes
  # nowhere, and the guest has to notice.
  narrow) MASK=0xffffffff GUEST_FAILS=1 ;;
esac
DEV="-device virtio-iommu-pci,bus=$BUS,addr=4.0,boot-bypass=$BYPASS"
DEV="$DEV -device edu,bus=$BUS,addr=5.0,dma_mask=$MASK"
DEV="$DEV -device edu,bus=$BUS,addr=6.0,dma_mask=$MASK"
DEV="$DEV -D trace.log"
for t in attach detach map unmap set_config report_fault device_reset; do
  DEV="$DEV -trace virtio_iommu_$t"
done
DRIVE=drive.py

verify() {
  bindings vioiommu 1
  bindings giomap 1
  want "^vioiommu: 1af4:1057, modern\$" "modern virtio-iommu device"
  case $VARIANT in
  closed)
    want "^vioiommu: page sizes ffffffff:fffff000, features f, bypass off\$" "closed configuration"
    result 5
    ;;
  narrow)
    result 2
    want "^FAIL: iommu translation: page 3, byte 1024 is ee, not " "report of the wrong data"
    ;;
  dead)
    want "^vioiommu: the device failed with 2 requests running\$" "timeout in the driver"
    result 4
    ;;
  *)
    want "^vioiommu: page sizes ffffffff:fffff000, features f, bypass on\$" "open configuration"
    result 12
    want "^PASS: iommu translation.* [1-9][0-9]* interrupts" "request interrupt"
    count "^vioiommu: 8 requests finished without an interrupt\$" 1 "requests rescued by the timer"
    want "^vioiommu: unbind with 3 requests in the device\$" "unbind during requests"
    ;;
  esac
}
