# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
case $VARIANT in
modern) TYPE=virtio-balloon-pci-non-transitional,deflate-on-oom=on ID=1045 PASSES=12 ;;
transitional) TYPE=virtio-balloon-pci-transitional ID=1002 PASSES=12 ;;
rebind)
  # Its memory stands in for the registers of devices that QEMU does not have.
  TYPE=virtio-balloon-pci ID=1002 PASSES=4
  DEV="-object memory-backend-ram,id=fake,size=1M,share=on -device ivshmem-plain,memdev=fake" ;;
rogue) TYPE=virtio-balloon-pci ID=1002 PASSES=3 ;;
*) TYPE=virtio-balloon-pci ID=1002 PASSES=12 ;;
esac
DEV="$DEV -device $TYPE,id=balloon0"
# QEMU writes down each page number that it gets, which is what drive.py
# trusts. query-balloon only repeats what the driver claims.
DEV="$DEV -D trace.log -trace virtio_balloon_handle_output"
DEV="$DEV -trace virtio_balloon_bad_addr -trace virtio_balloon_set_config"
DRIVE=drive.py

verify() {
  want "^pci .* 1af4:$ID " "PCI ID 1af4:$ID"
  result "$PASSES"
  reject "not aligned" "page inside another one"
  bindings udi_vioballoon 1
  bindings giomap 1
  want "^vioballoon: unbound \([1-9][0-9]* interrupts\)\$" "driver unbind"
  if [ "$VARIANT" = rebind ]; then
    count "^vioballoon: the device does not offer VIRTIO_F_VERSION_1\$" 2 "refusals of an old device"
    count "^vioballoon: 2 queues, need 3\$" 2 "refusals for a missing queue"
    count "^vioballoon: queue 0 is not available\$" 2 "refusals of an empty queue"
    count "^vioballoon: queue 0 notify offset outside the notify structure\$" 2 "refusals of an offset"
    want "^vioballoon: 100 pages in, 100 out, 0 back by reset\$" "page count at unbind"
    return
  fi
  if [ "$VARIANT" = rogue ]; then
    count "^vioballoon: queue 0: device returned bad id 65535\$" 1 "bad descriptors noticed"
    want "^vioballoon: 50 pages in, 0 out, 60 back by reset\$" "page count at unbind"
    return
  fi
  count "^vioballoon: no answer for 10 pages\$" 1 "timeouts of the late answer"
  count "^vioballoon: the device has answered after all\$" 1 "late answers"
  count "^vioballoon: finished without an interrupt\$" 1 "requests finished by the timer"
  case $VARIANT in
  # The dead device has the first part of 100 pages, up to a full batch.
  modern) want "^vioballoon: 1030 pages in, 730 out, 384 back by reset\$" "page count at unbind" ;;
  transitional) want "^vioballoon: 1020 pages in, 720 out, 384 back by reset\$" "page count at unbind" ;;
  *) want "^vioballoon: 1020 pages in, 1020 out, 0 back by reset\$" "page count at unbind" ;;
  esac
  if [ -n "$VARIANT" ]; then
    count "^vioballoon: no answer for 84 pages\$" 1 "timeouts of the dead device"
  else
    count "^vioballoon: no answer" 1 "timeouts in all"
  fi
}
