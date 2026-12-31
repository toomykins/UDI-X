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
    result 4
    want "^viopmem: the device failed during a flush\$" "timeout in the driver"
    want "^viopmem: device needs a reset " "failure that the device reports"
    want "^viopmem: the device failed while idle\$" "reaction to it"
    ! grep -q flush_done "$RUN/trace.log" || fail "QEMU has flushed"
    unchanged "$RUN/pmem.img"
    ;;
  *)
    result 8
    want "^PASS: pmem flush .* [1-9][0-9]* interrupts" "flush interrupt"
    # one request for the first of 8 flushes, one for the others, one at unbind
    count "^viopmem: a flush finished without an interrupt\$" 3 "requests rescued by the timer"
    want "^viopmem: unbind with a request in the device\$" "unbind during flushes"
    want "^viopmem: released after 4 requests, 0 failed\$" "end of the first device"
    want "^viopmem: released after 3 requests, 3 failed\$" "end of the second device"
    [ "$(grep -c "flush_done fsync return=0" "$RUN/trace.log")" = 4 ] ||
      fail "QEMU has not flushed the first device 4 times"
    # after QEMU's end as well
    cmp "$RUN/expected.img" "$RUN/pmem.img" || fail "pmem.img at the end"
    ;;
  esac
}
