# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# On x86-64 the plain boot uses q35 and the others pc. The backends reserve
# address space only: QEMU allocates the pages that somebody touches.
SIZE=1536M OPTS=block-size=2M PASSES=2
case $VARIANT in
  "") [ "$ARCH" != x86_64 ] || MACHINE=q35
    PASSES=9 ;;
  nodes) SIZE=512M PASSES=4
    # Without a plugged block, the memory is not even in the address space.
    OPTS=block-size=4M,dynamic-memslots=on,node=1 ;;
  rebind) PASSES=4 ;;
  odd) PASSES=5 ;;
  dead) PASSES=3
    OPTS=block-size=1M,requested-size=16M
    # QEMU has this older behaviour on x86 only.
    [ "$ARCH" != x86_64 ] || OPTS=$OPTS,unplugged-inaccessible=off ;;
esac
DEV="-m 256M,maxmem=2G"
if [ "$VARIANT" = nodes ]; then
  DEV="$DEV -object memory-backend-ram,id=main,size=256M"
  DEV="$DEV -numa node,nodeid=0,memdev=main -numa node,nodeid=1"
fi
DEV="$DEV -object memory-backend-ram,id=ram0,size=$SIZE,reserve=off"
DEV="$DEV -device virtio-mem-pci,id=mem0,memdev=ram0,$OPTS"
if [ "$VARIANT" = nodes ]; then
  DEV="$DEV -object memory-backend-ram,id=ram1,size=$SIZE,reserve=off"
  DEV="$DEV -device virtio-mem-pci,id=mem1,memdev=ram1,block-size=4M,dynamic-memslots=on"
fi
# Its memory stands in for the registers of devices that QEMU does not have.
[ "$VARIANT" != odd ] ||
  DEV="$DEV -object memory-backend-ram,id=fake,size=1M,share=on -device ivshmem-plain,memdev=fake"
DEV="$DEV -D trace.log -trace virtio_mem_plug_request -trace virtio_mem_unplug_request"
DEV="$DEV -trace virtio_mem_unplug_all_request"
DRIVE=drive.py
# Both wait for the driver to give up after 30 seconds. On a busy host that can
# take minutes, as the guest's clock then loses ticks. Virtual time makes it
# short. drive.py cannot follow, and is not needed.
case $VARIANT in odd|dead) DRIVE= DEV="$DEV -icount shift=7,sleep=off" ;; esac

verify() {
  result "$PASSES"
  want "^pci .* 1af4:1058 " "virtio-mem-pci device"
  n=1
  [ "$VARIANT" != nodes ] || n=2
  bindings udi_viomem "$n"
  bindings giomap "$n"
  if [ "$VARIANT" = odd ]; then
    count "^viomem: impossible memory range\$" 8 "refusals of an impossible range"
    count "^viomem: too many blocks\$" 1 "refusals of too many blocks"
    count "^viomem: the device has answered after all\$" 1 "late answers"
    want "^viomem: queue 0: device returned bad id 77\$" "report of a bad queue"
    count "^viomem: unbound \([0-9]* interrupts\)\$" 11 "unbinds"
    return
  fi
  case $VARIANT in
  "")
    want "^viomem: finished without an interrupt\$" "request finished by the timer"
    want "^viomem: unbind with a request in the device\$" "unbind during a request"
    # It cannot know about the third block, whose answer it has not seen.
    want "^viomem: released after [0-9]+ requests, 2 blocks stay plugged\$" "plugged blocks at unbind" ;;
  nodes) count "^viomem: released after [0-9]+ requests, 0 blocks stay plugged\$" 2 "empty devices at unbind" ;;
  rebind) count "^viomem: unbind with a request in the device\$" 2 "unbinds during a request"
    count "^viomem: 4 blocks plugged, 8 requested\$" 2 "plugged blocks found at bind" ;;
  esac
  if [ "$VARIANT" = dead ]; then
    want "^viomem: 0 blocks plugged, 16 requested\$" "size requested before the start"
    count "^viomem: no answer from the device\$" 1 "timeouts of the dead device"
    want "^viomem: unbound " "driver unbind"
    ! grep -q virtio_mem_ "$RUN/trace.log" || fail "QEMU got a request"
    return
  fi
  reject "^viomem: no answer" "timeout"
  want "^viomem: unbound \([1-9][0-9]* interrupts\)\$" "driver unbind after interrupts"
}
