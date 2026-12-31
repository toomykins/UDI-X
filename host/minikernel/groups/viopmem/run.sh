# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The first device has a file behind it, which drive.py reads. The second has
# anonymous memory: QEMU's fsync() fails, and so does every flush. The traces
# show the flushes that reached QEMU and what became of them.
SHARE=on
case $VARIANT in
  "") MACHINE=q35 ;;
  # The guest's stores stay in QEMU, although the device flushes. The host has
  # to notice, which shows that its comparison can fail.
  private) SHARE=off GUEST_FAILS=1 ;;
esac
DEV="-m maxmem=2G"
DEV="$DEV -object memory-backend-file,id=file,mem-path=pmem.img,size=2M,share=$SHARE"
DEV="$DEV -device virtio-pmem-pci,id=pmem0,memdev=file"
DEV="$DEV -object memory-backend-ram,id=ram,size=4M"
DEV="$DEV -device virtio-pmem-pci,id=pmem1,memdev=ram"
DEV="$DEV -D trace.log -d trace:virtio_pmem_flush_request,trace:virtio_pmem_flush_done"
DRIVE=drive.py

prepare() {
  pattern 1 2097152 > "$RUN/pmem.img"
  keep "$RUN/pmem.img"
}

verify() {
  bindings viopmem 2
  bindings giomap 2
  want "^viopmem: 1af4:105b, modern\$" "modern virtio-pmem device"
  want "^viopmem: 00000000:00200000 bytes at 00000001:" "size of the first device"
  want "^viopmem: 00000000:00400000 bytes at 00000001:" "size of the second device"
  case $VARIANT in
  private)
    result 2
    want "^FAIL: pmem file: differs at 0\$" "report of the stores that got lost"
    unchanged "$RUN/pmem.img"
    ;;
  dead)
    result 3
    want "^viopmem: the device failed with 2 flushes running\$" "timeout in the driver"
    ! grep -q flush_done "$RUN/trace.log" || fail "QEMU has flushed"
    unchanged "$RUN/pmem.img"
    ;;
  *)
    result 8
    want "^PASS: pmem flush .* [1-9][0-9]* interrupts" "flush interrupt"
    count "^viopmem: 8 flushes finished without an interrupt\$" 1 "flushes rescued by the timer"
    want "^viopmem: unbind with 3 flushes in the device\$" "unbind during flushes"
    want "^viopmem: released after 12 flushes, 0 failed\$" "end of the first device"
    want "^viopmem: released after 3 flushes, 3 failed\$" "end of the second device"
    # after QEMU's end as well
    cmp "$RUN/expected.img" "$RUN/pmem.img" || fail "pmem.img at the end"
    ;;
  esac
}
