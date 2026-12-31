# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# QEMU shares three directories in $RUN, where it also runs: rw as it is, ro
# read-only, and map with owners and modes in extra files. Each has another
# device type. The slow variant limits one share to 300 bytes a second, so that
# requests stay in the device. On x86-64 it also is the one on a PCIe bus.
[ "$VARIANT" != slow ] || [ "$ARCH" != x86_64 ] || MACHINE=q35
case $MACHINE in virt*|q35) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac

# share <id> <device> <slot> <options>
share() {
  DEV="$DEV -fsdev local,id=$1,path=$1,$4"
  DEV="$DEV -device $2,bus=$BUS,addr=$3,fsdev=$1,mount_tag=$1-share"
}
if [ "$VARIANT" = slow ]; then
  share rw virtio-9p-pci 5 security_model=none,throttling.bps-read=300
else
  share rw virtio-9p-pci 5 security_model=none
  share ro virtio-9p-pci-transitional 6 security_model=none,readonly=on
  share map virtio-9p-pci-non-transitional 7 security_model=mapped-file
fi
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

prepare() {
  mkdir "$RUN/rw" "$RUN/ro" "$RUN/ro/many" "$RUN/map"
  pattern 1 100000 > "$RUN/rw/data.bin"
  pattern 2 100000 > "$RUN/ro/data.bin"
  pattern 3 100000 > "$RUN/map/data.bin"
  pattern 4 100 > "$RUN/rw/small.bin"
  echo gone > "$RUN/rw/gone"
  echo moved > "$RUN/rw/old"
  i=100
  while [ $i -lt 250 ]; do : > "$RUN/ro/many/entry-$i"; i=$((i + 1)); done
  # One wrong byte, which the guest has to find.
  [ "$VARIANT" != corrupt ] ||
    printf 'X' | dd of="$RUN/ro/data.bin" bs=1 seek=54321 conv=notrunc 2>/dev/null
  ls -lR "$RUN/ro" > "$RUN/ro.list"
  keep "$RUN/ro/data.bin"
  mv "$RUN/ro/data.bin.orig" "$RUN/ro.orig"
}

# same <seed> <bytes> <file>: what the guest wrote
same() { pattern "$1" "$2" | cmp - "$RUN/$3" || fail "$3 differs"; }

verify() {
  if [ "$VARIANT" = slow ]; then
    result 8
    bindings vio9p 1
    count '^vio9p: type 116, tag [0-9]+ timed out$' 4 "requests that timed out in the device"
    count '^vio9p: a waiting request timed out$' 1 "requests that timed out waiting"
    count '^vio9p: late reply to tag [0-9]+ dropped$' 4 "late replies"
    want '^vio9p: released after ' "driver unbind"
    return
  fi
  cmp "$RUN/ro.orig" "$RUN/ro/data.bin" || fail "the read-only file changed"
  ls -lR "$RUN/ro" | cmp - "$RUN/ro.list" || fail "the read-only directory changed"
  bindings vio9p 3
  bindings giomap 3
  count '^vio9p: 1af4:1009, transitional, driven as modern$' 2 "devices with ID 1009"
  count '^vio9p: 1af4:1049, modern$' 1 "devices with ID 1049"
  if [ "$VARIANT" = corrupt ]; then
    result 3
    want '^FAIL: ro-share: data.bin byte 54321 ' "report of the wrong byte"
    return
  fi
  result 14
  count '^PASS: reads: .* [1-9][0-9]* interrupts$' 3 "reads with interrupts"
  want '^vio9p: [1-9] replies without an interrupt$' "replies found by the timer"
  count '^vio9p: device needs a reset ' 1 "device failure"
  count '^vio9p: released after ' 3 "drivers unbound"

  same 5 50000 rw/out.bin
  [ "$(cat "$RUN/rw/dir/new")" = moved ] || fail "rw/dir/new is not the renamed file"
  [ ! -e "$RUN/rw/old" ] || fail "rw/old still exists"
  [ ! -e "$RUN/rw/gone" ] || fail "rw/gone still exists"
  same 6 3000 map/owned
  for line in virtfs.uid=1234 virtfs.gid=5678 virtfs.mode=33156; do	# 0100604
    grep -qx "$line" "$RUN/map/.virtfs_metadata/owned" || fail "map/owned has no $line"
  done
}
