# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# One virtio-serial-pci with QEMU's 31 ports: a virtconsole and four
# virtserialports, one of them numbered beyond what the driver serves. Every
# chardev is a socket that drive.py opens and closes.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
chardev() { echo "-chardev socket,id=$1,path=$1,server=on,wait=off"; }
DRIVE=drive.py

if [ "$VARIANT" = single ]; then
  # A device without VIRTIO_CONSOLE_F_MULTIPORT, and a modern-only one with
  # one port besides the console's and without the event index.
  DEV="-device virtio-serial-pci,id=a,bus=$BUS,addr=4,max_ports=1"
  DEV="$DEV $(chardev p0) -device virtconsole,bus=a.0,chardev=p0,id=port0"
  DEV="$DEV -device virtio-serial-pci,id=b,bus=$BUS,addr=5,max_ports=2,disable-legacy=on,event_idx=off"
  DEV="$DEV $(chardev p1) -device virtserialport,bus=b.0,nr=1,chardev=p1,id=port1"
else
  # The name has 62 letters, then a character of two bytes across the limit
  # of an attribute, and is longer than the driver's message buffer.
  LONG=$(printf 'org.udi-x.abcdefghijklmnopqrstuvwxyzabcdefghijklmnopqrstuvwxyz\303\251')
  LONG=$LONG.$LONG.$LONG
  DEV="-device virtio-serial-pci,id=a,bus=$BUS,addr=4"
  DEV="$DEV $(chardev p0) -device virtconsole,bus=a.0,chardev=p0,id=port0"
  DEV="$DEV $(chardev p1) -device virtserialport,bus=a.0,nr=1,chardev=p1,id=port1,name=org.udi-x.one"
  DEV="$DEV $(chardev p3) -device virtserialport,bus=a.0,nr=3,chardev=p3,id=port3,name=$LONG"
  DEV="$DEV -device virtserialport,bus=a.0,nr=7,id=port7"
  DEV="$DEV -device virtserialport,bus=a.0,nr=9,id=port9"
  DEV="$DEV $(chardev p5)"
  # drive.py changes one byte on its way to port 1
  if [ "$VARIANT" = corrupt ]; then GUEST_FAILS=1; fi
fi

verify() {
  if [ "$VARIANT" = single ]; then
    bindings vioserial 2
    bindings portmap 2
    result 4
    want "^vioserial: 1af4:1003, transitional" "transitional device"
    want "^vioserial: 1af4:1043, modern\$" "modern device"
    want "^vioserial: running \(4 queues of 8/64/32/32 entries, event index\)\$" "device with one port"
    want "^vioserial: running \(6 queues of 8/64/32/32/8/64 entries\)\$" "device with two ports"
    count "^vioserial: unbound \([1-9][0-9]* interrupts\)\$" 2 "driver unbinds"
    return
  fi
  bindings vioserial 1
  bindings portmap 4
  want "^vioserial: running \(18 queues" "queues for eight ports"
  want "^vioserial: port 9 refused, only 8 are served\$" "refused port"
  if [ "$VARIANT" = corrupt ]; then
    result 2
    want "^FAIL: port 1: received byte 1000 is " "report of the changed byte"
    return
  fi
  if [ "$VARIANT" = broken ]; then
    result 4
    want "^vioserial: device needs a reset \(status 0x4f\)\$" "device failure"
    count "^vioserial: device failed\$" 1 "report of the failure"
    count "^vioserial: unbound \([1-9][0-9]* interrupts\)\$" 2 "driver unbinds"
    return
  fi
  result 13
  want "^PASS: .* at once, [1-9][0-9]* interrupts\$" "interrupt count"
  # QEMU's leak, for which the driver has spare slots
  count "^vioserial: port 1: the device kept 1 buffer\(s\)\$" 3 "buffers kept by QEMU"
  count "^vioserial: unbound \([1-9][0-9]* interrupts\)\$" 4 "driver unbinds"
}
