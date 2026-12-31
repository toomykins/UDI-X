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
DEV="$DEV -drive if=none,id=rw,format=raw,file=rw.img -device virtio-blk-device,drive=rw"
DEV="$DEV -drive if=none,id=ro,format=raw,file=ro.img,readonly=on -device virtio-blk-device,drive=ro"
# So slow that a read is still under way when the driver is unbound: the
# second 64 KiB take almost four seconds, also if the host is busy.
DEV="$DEV -drive if=none,id=slow,format=raw,file=slow.img,readonly=on,throttling.bps-total=16384"
DEV="$DEV -device virtio-blk-device,drive=slow"
DEV="$DEV -netdev dgram,id=net,local.type=unix,local.path=qemu,remote.type=unix,remote.path=host"
DEV="$DEV -device virtio-net-device,netdev=net,mac=52:54:00:4d:4b:01"
DEV="$DEV -object rng-builtin,id=rng -device virtio-rng-device,rng=rng"
DRIVE=drive.py

prepare() {
  pattern 1 1048576 > "$RUN/rw.img"
  pattern 2 1048576 > "$RUN/ro.img"
  pattern 3 1048576 > "$RUN/slow.img"
  { head -c 51200 "$RUN/rw.img"; pattern 4 65536; tail -c +116737 "$RUN/rw.img"; } > "$RUN/written.img"
  keep "$RUN/ro.img"
  keep "$RUN/slow.img"
}

verify() {
  # The other slots are empty and must not appear.
  count "^plat virtio_mmio@[0-9a-f]+ virtio,mmio reg0 [0-9a-f]+\+(1000|200) irq " 5 "virtio devices"
  count "^plat " 5 "devices on the platform bus"
  bindings vioblk 3
  bindings vionet 1
  bindings viorng 1
  bindings vioinput 0
  count "virtio-mmio version $VERSION" 5 "transports of version $VERSION"
  cmp "$RUN/rw.img" "$RUN/written.img" || fail "the disk is not as written"
  unchanged "$RUN/ro.img"
  unchanged "$RUN/slow.img"
  result 7
}
