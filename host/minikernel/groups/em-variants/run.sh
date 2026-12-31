# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Each NIC's cable is a Unix socket, with drive.py at the other end. The
# plain boot has all three models, in slots that share one interrupt line.
# The variants named after a model run the long list of checks on it alone.
DRIVE=drive.py
[ "$VARIANT" != e1000e ] || [ "$ARCH" != x86_64 ] || MACHINE=q35
case $MACHINE in virt*|q35*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac

# nic <model> <QEMU device> <last byte of the MAC address> <slot>
nic() {
  case $VARIANT-$1 in
    badmac-*|mixed-82544gc|mixed-e1000e) FIRST=53 ;;	# a group address
    *) FIRST=52 ;;
  esac
  DEV="$DEV -netdev stream,id=net-$1,server=on,addr.type=unix,addr.path=$1"
  DEV="$DEV -device $2,id=nic-$1,netdev=net-$1,mac=$FIRST:54:00:4d:45:$3,romfile=,bus=$BUS,addr=$4"
}
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1
case $VARIANT in ''|badmac|mixed|82544gc) nic 82544gc e1000-82544gc 01 4 ;; esac
case $VARIANT in ''|badmac|mixed|82545em|corrupt) nic 82545em e1000-82545em 02 8 ;; esac
case $VARIANT in ''|badmac|mixed|e1000e) nic e1000e e1000e 03 c ;; esac

# identified <PCI ID> <family> <PHY ID>: what the driver read from the chip
identified() {
  want "^em: 8086:$1 rev [0-9a-f]+, family $2\$" "identification of 8086:$1"
  case $VARIANT in badmac|mixed) ;; *) want "^em: PHY $3\$" "PHY $3" ;; esac
}

# The kernel asks every driver on the line at each interrupt. The guest says how
# many came while only a neighbour worked. A driver that claims those too has
# counted nearly all.
shares() {
  sed -n 's/^line: \([0-9]*\) interrupts, \([0-9]*\) not for .*/line \1 \2/p
    s/^em: unbound .* \([0-9]*\) interrupts, .*/claimed \1/p' "$RUN/log" |
    awk '$1 == "line" { all = $2; others = $3 }
      $1 == "claimed" { n++; print "claimed " $2 " of " all " interrupts, " others " for others"
        if ($2 == 0 || others < 64 || $2 > all - others / 2) bad = 1 }
      END { exit bad || n != 3 }' || fail "interrupts of another NIC claimed, or none"
}

verify() {
  case $VARIANT in ''|badmac|mixed|82544gc) identified 100c 82544 01410c30 ;; esac
  case $VARIANT in
    ''|badmac|mixed|82545em|corrupt) identified 100f 82540/82545/82546 01410c20 ;;
  esac
  case $VARIANT in ''|badmac|mixed|e1000e) identified 10d3 8257x 01410cb1 ;; esac
  reject "^em: (NVM|MAC from|note:|PHY setup|bring-up|quiesce)" "complaint from the driver"
  case $VARIANT in
    '')
      bindings udi_em 3
      bindings netmap 3
      result 10
      shares
      count "^em: unbound \\([1-9][0-9]* tx, [1-9][0-9]* rx, 0 rx errors, [1-9][0-9]* interrupts, 0 resets\\)\$" 3 "clean unbinds" ;;
    badmac)
      bindings udi_em 0
      count "^em: probe failed: no MAC address \\(RAR0 invalid\\)\$" 1 "refusals by the 82544"
      count "^em: probe failed: no MAC address in RAR0 or the NVM\$" 2 "refusals with an NVM"
      result 1 ;;
    mixed)
      bindings udi_em 1
      bindings netmap 1
      count "^em: probe failed: no MAC address" 2 "refusals"
      result 3 ;;
    corrupt)
      bindings udi_em 1
      result 1
      want "^FAIL: 82545em receive: frame 5, byte 700 " "report of the changed byte" ;;
    *)
      bindings udi_em 1
      bindings netmap 1
      result 12
      count "^em: transmit stalled\$" 1 "transmit stalls"
      count "^em: full reset\$" 2 "resets"
      want "^em: unbound .* 0 rx errors, [1-9][0-9]* interrupts, 2 resets\\)\$" "driver unbind" ;;
  esac
}
