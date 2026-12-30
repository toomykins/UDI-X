# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The devices and checks of ../virtio-transitional behind bridges of a q35. The
# plain boot has each non-transitional device in the slot of its own root port.
# QEMU's transitional types are conventional PCI devices: they share a bus
# behind a PCIe-to-PCI bridge.
MACHINE=q35
BRIDGES=
if [ "$VARIANT" = conventional ]; then
  KIND=transitional
  BRIDGES="-device pcie-root-port,id=port0,chassis=1,addr=4 -device pcie-pci-bridge,id=pci,bus=port0"
  place() { echo "bus=pci,addr=$((1 + $1))"; }
else
  KIND=non-transitional
  for n in 0 1 2 3 4; do
    BRIDGES="$BRIDGES -device pcie-root-port,id=port$n,chassis=$((n + 1)),addr=$((n + 4))"
  done
  place() { echo "bus=port$1"; }
fi
. "$HERE/groups/virtio-transitional/common.sh"
devices
DEV="$BRIDGES $DEV"
DRIVE=../virtio-transitional/drive.py

verify() {
  result 16
  verify_all
}
