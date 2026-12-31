# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# "user" has QEMU's default ports and line, 0x300 and 9. With ACPI that line
# belongs to the power management function.
MACHINE=pc,acpi=off
[ "$VARIANT" != isapc ] || MACHINE=isapc
IRQ=5
# The driver's timer still moves the data. The guest has to notice that no
# interrupt arrives on the declared line.
[ "$VARIANT" != wrongirq ] || IRQ=3 GUEST_FAILS=1
# The host flips one bit in one frame. The guest has to notice.
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1
DEV="-netdev user,id=n0 -netdev stream,id=n1,server=on,addr.type=unix,addr.path=wire"
[ "$VARIANT" != isapc ] || DEV="$DEV -cpu max"
DEV="$DEV -device ne2k_isa,id=user,netdev=n0,mac=52:54:00:80:29:0a"
DEV="$DEV -device ne2k_isa,id=wire,iobase=0x320,irq=$IRQ,netdev=n1,mac=52:54:00:80:29:0b"
DRIVE=drive.py

verify() {
  want "^isa 5043:80d6 reg0 io 300\+20 irq 9\$" "declaration of the default card"
  bindings ne2000 2
  bindings netmap 2
  count "^udi: bound ne2000 +#[01] to isa 5043:80d6\$" 2 "bindings to ISA devices"
  # The card that is not there is refused in each load, of which the reload
  # test has six.
  loads=1
  case $VARIANT in
  corrupt)
    result 2
    want "^FAIL: lengths: frame 700 of 700 bytes, byte 321 " "report of the wrong byte"
    ;;
  wrongirq)
    result 1
    want "^FAIL: exchange: no interrupt on line 5\$" "report of the missing interrupts"
    ;;
  *)
    result 15
    want "^PASS: user: .* [1-9][0-9]* interrupts\$" "interrupt"
    count "^ne2000: bad receive header, reset\$" 4 "lost places in the ring"
    # after the test has masked the card's interrupts
    count "^ne2000: transmitter stands still, reset\$" 1 "transmitter stalls"
    loads=7
    ;;
  esac
  count "^ne2000: no usable card " $loads "refusals of the card that is not there"
}
