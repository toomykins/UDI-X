# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# QEMU's virtio-mmio slots have the legacy register layout unless told
# otherwise.
VERSION="1 \(legacy\)"
if [ "$VARIANT" = modern ]; then
  VERSION="2 \(modern\)"
  DEV="-global virtio-mmio.force-legacy=false"
fi
# Reads of sector 1500 fail. The limit keeps a read in progress while the guest
# unbinds the driver.
DEV="$DEV -drive if=none,id=sd,format=raw,file.driver=blkdebug,file.image.driver=file"
DEV="$DEV,file.image.filename=disk.img,file.inject-error.0.event=read_aio"
DEV="$DEV,file.inject-error.0.sector=1500,throttling.iops-total=40"
DEV="$DEV -device virtio-scsi-device,id=scsi -device scsi-hd,bus=scsi.0,drive=sd"
DEV="$DEV -chardev socket,id=wire,path=wire,server=on,wait=off"
# Unlike virtconsole, virtserialport keeps what the host does not take.
DEV="$DEV -device virtio-serial-device,id=ser -device virtserialport,bus=ser.0,nr=1,chardev=wire"
DEV="$DEV -device virtio-gpu-device,id=gpu"
# Input for the display goes to the mouse, other input to the other two.
DEV="$DEV -device virtio-keyboard-device -device virtio-tablet-device"
DEV="$DEV -device virtio-mouse-device,display=gpu"
DRIVE=drive.py

prepare() {
  pattern 1 1048576 > "$RUN/disk.img"
  # One wrong bit, which the guest has to find.
  [ "$VARIANT" != corrupt ] || python3 -I - "$RUN/disk.img" <<'EOF'
import sys

with open(sys.argv[1], "r+b") as image:
    image.seek(700000)
    byte = image.read(1)[0]
    image.seek(700000)
    image.write(bytes([byte ^ 1]))
EOF
  keep "$RUN/disk.img"
}
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

verify() {
  count "^plat virtio_mmio@[0-9a-f]+ virtio,mmio reg0 [0-9a-f]+\+(1000|200) irq " 6 "virtio devices"
  bindings vioscsi 1
  bindings vioserial 1
  bindings viogpu 1
  bindings vioinput 3
  bindings vioblk 0
  bindings vionet 0
  bindings viorng 0
  count "virtio-mmio version $VERSION" 6 "transports of version $VERSION"
  unchanged "$RUN/disk.img"
  if [ "$VARIANT" = corrupt ]; then
    result 1
    want "^FAIL: scsi: byte 700000 is wrong\$" "report of the changed bit"
    return
  fi
  result 15
  count "^(vioscsi|vioserial|viogpu|vioinput): unbound \([1-9][0-9]* interrupts\)\$" 6 "unbinds after interrupts"
}
