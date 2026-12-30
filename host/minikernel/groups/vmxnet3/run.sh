# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# One adapter has QEMU's user network with its gateway. drive.py has the other
# end of the second one's wire. Slots 5 and 9 share an interrupt line.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
DEV="-netdev user,id=user0,restrict=on"
DEV="$DEV -device vmxnet3,id=nic0,bus=$BUS,addr=5.0,netdev=user0,mac=52:54:00:07:b0:01"
DEV="$DEV -netdev stream,id=wire0,server=on,addr.type=unix,addr.path=$RUN/wire"
DEV="$DEV -device vmxnet3,id=nic1,bus=$BUS,addr=9.0,netdev=wire0,mac=52:54:00:07:b0:02"
DRIVE=drive.py
# drive.py damages one byte of a frame. The guest has to notice.
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

# Both adapters are asked at every interrupt of their line, and mostly one has
# raised it. If they claimed what is not theirs, the sum would be twice the
# line's count.
shares() {
  sed -n 's/^udi_vmxnet3: unbound: .* bad, \([0-9]*\) interrupts.*/claimed \1/p
    s/^PASS: vmxnet3 unbound twice.* \([0-9]*\) interrupts on the line.*/line \1/p' "$RUN/log" |
    awk '$1 == "line" { line = $2 } $1 == "claimed" { sum += $2; n++; if ($2 == 0) none = 1 }
      END { printf "claimed %d of %d interrupts\n", sum, line
        exit !(n == 2 && !none && line && sum < line * 3 / 2) }' ||
    fail "interrupts of the other adapter claimed, or none"
}

prepare() { rm -f "$RUN/wire"; }

verify() {
  bindings udi_vmxnet3 2
  bindings netmap 2
  want "^udi_vmxnet3: address 52:54:00:07:b0:01\$" "first address"
  want "^udi_vmxnet3: address 52:54:00:07:b0:02\$" "second address"
  if [ "$VARIANT" = corrupt ]; then
    result 2
    want "^FAIL: vmxnet3 receive: frame 117, 337 bytes: byte 200 " "report of the damaged byte"
    return
  fi
  result 15
  want "^PASS: vmxnet3 gateway: .* [1-9][0-9]* interrupts" "interrupts with the gateway"
  count "^udi_vmxnet3: transmit timeout\$" 1 "transmit timeouts"
  count "^udi_vmxnet3: queue error: " 1 "queue errors"
  count "^udi_vmxnet3: completion of idle receive descriptor " 1 "bad completions"
  count "^udi_vmxnet3: reset\$" 4 "resets"
  want "^udi_vmxnet3: unbound: .* 8 dropped, 3 bad, .* 4 resets\$" "unbind of the second adapter"
  shares
}
