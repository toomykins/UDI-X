# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Slots 5, 9 and 13 share an interrupt line on all of these machines.
case $MACHINE in pc*) BUS=pci.0 ;; *) BUS=pcie.0 ;; esac
for p in 0 1 2 3 4 5 6; do
  DEV="$DEV -chardev socket,id=port$p,path=$RUN/port$p,server=on,wait=off"
done
SECOND=port1 THIRD=port2
if [ "$VARIANT" = crossed ]; then
  # Two cables are swapped. The guest has to notice, which shows that the
  # test tells ports apart.
  SECOND=port2 THIRD=port1 GUEST_FAILS=1
fi
DEV="$DEV -device pci-serial-4x,bus=$BUS,addr=0x5,chardev1=port0,chardev2=$SECOND"
DEV="$DEV,chardev3=$THIRD,chardev4=port3"
DEV="$DEV -device pci-serial-2x,bus=$BUS,addr=0x9,chardev1=port4,chardev2=port5"
DEV="$DEV -device pci-serial,bus=$BUS,addr=0xd,chardev=port6"
DRIVE=drive.py

# All three drivers are asked at every interrupt of the line. Several cards may
# have raised one while all ports are busy, so about 1.7 claims per interrupt
# are normal. A card that claims every interrupt brings it above 2.
claims() {
  sed -n 's/^uart: \([124]\)-port card unbound after \([0-9]*\) interrupts$/claimed \2/p
    s/^PASS: every card unbound.* \([0-9]*\) interrupts on the line$/line \1/p' "$RUN/log" |
    awk '$1 == "line" { line = $2 } $1 == "claimed" { sum += $2; n++; if ($2 == 0) none = 1 }
      END { printf "%d claims for %d interrupts\n", sum, line
        exit !(n == 3 && !none && line && sum < line * 2) }' ||
    fail "a card claimed interrupts of the others, or none"
}

verify() {
  bindings udi_uart_multi 2
  bindings udi_uart 1
  bindings portsmap 7
  bindings serialmap 0
  count "^uart: port [0-3]: 16550A, 16-byte transmit FIFO\$" 7 "ports probed"
  if [ "$VARIANT" = crossed ]; then
    result 4
    want "^FAIL: port 1: received byte [0-9]+ is " "report of data for another port"
    return
  fi
  result 13
  want "^PASS: 12288 bytes .* [1-9][0-9]* interrupts" "interrupt count"
  claims
}
