# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
OPTS=
case $VARIANT in
pcie)	# q35 on x86-64; the other two have PCI Express anyway. The plain
	# virtqueue rules, without the event index.
	[ "$ARCH" != x86_64 ] || MACHINE=q35
	OPTS=,event_idx=off,indirect_desc=off ;;
wrong)	# drive.py moves one finger to another place than it says. The guest
	# has to notice, which shows that its comparison can fail.
	GUEST_FAILS=1 ;;
esac
DEV="-device virtio-multitouch-pci,id=touch,addr=5$OPTS"
DRIVE=drive.py

verify() {
  bindings vioinput 1
  bindings mtmap 1
  bindings inputmap 0
  want '^vioinput: "QEMU Virtio MultiTouch" 0627:0003$' "device name from the driver"
  want '^vioinput:  touch, 5 buttons, leds 0x00$' "device kind from the driver"
  want '^vioinput: 11 contacts, slots 0\.\.10, X 0\.\.32767, Y 0\.\.32767$' "slots and ranges"
  if [ "$VARIANT" = wrong ]; then
    result 6
    want "^FAIL: touch random 7: " "report of the wrong position"
    return
  fi
  result 13
  want "^PASS: touch interrupts: [1-9][0-9]* " "interrupts"
  want "^vioinput: released \\([1-9][0-9]* events, [1-9][0-9]* batches, 2 drops\\)\$" "driver unbind"
}
