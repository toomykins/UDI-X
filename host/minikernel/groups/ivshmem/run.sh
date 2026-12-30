# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Slot 5 has ivshmem-plain on a file, slot 6 ivshmem-doorbell on a socket.
# drive.py is the ivshmem server and the other peer.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
VECTORS=4 HEARD=4 LISTED=4 IOEVENTFD=on
case $VARIANT in
corrupt) GUEST_FAILS=1 ;;		# the host changes one bit
fewer)	HEARD=2 ;;			# the server connects two of four vectors
many)	VECTORS=300 HEARD=256 LISTED=256 IOEVENTFD=off ;;
esac
DEV="-object memory-backend-file,id=file,mem-path=plain.img,size=16M,share=on"
DEV="$DEV -device ivshmem-plain,bus=$BUS,addr=5.0,memdev=file"
DEV="$DEV -chardev socket,id=peers,path=peers,server=on,wait=on"
DEV="$DEV -device ivshmem-doorbell,bus=$BUS,addr=6.0,chardev=peers,vectors=$VECTORS,ioeventfd=$IOEVENTFD"
DRIVE=drive.py

prepare() { truncate -s 16M "$RUN/plain.img"; }

verify() {
  bindings udi_ivshmem 2
  bindings giomap 2
  want "^udi_ivshmem: 16384 KiB, no doorbell\$" "report of the plain device"
  want "^udi_ivshmem: 1024 KiB, doorbell, ID 5, $HEARD of $LISTED vectors receive\$" "report of the doorbell device"
  if [ "$VARIANT" = corrupt ]; then
    result 2
    want "^FAIL: ivshmem-plain: byte 77777 is " "report of the wrong byte"
    return
  fi
  result 12
  count "^udi_ivshmem: unbound after 0 events\$" 1 "unbind of the plain device"
  count "^udi_ivshmem: unbound after [1-9][0-9]* events\$" 1 "unbind of the doorbell device"
}
