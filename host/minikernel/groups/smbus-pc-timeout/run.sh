# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
DEV="-trace smbus_transaction -trace smbus_ioport_writeb -D $RUN/trace.log"
[ "$VARIANT" != q35 ] || MACHINE=q35
prepare() { rm -f "$RUN/trace.log"; }

verify() {
  bindings udi_i801 1
  bindings giomap 1
  result 2
  count "^udi_i801: transfer to 50 timed out, status 01\$" 5 "transfers that timed out"
  [ "$VARIANT" = q35 ] && chip=ICH9 || chip=PIIX4
  want "^udi_i801: $chip, polled\$" "polled $chip"
  want "^udi_i801: unbound after 0 interrupts\$" "driver unbind"
  # KILL, and KILL off again, is all that this driver writes to the control
  # register without START.
  for v in 48 02 00; do
    n=$(grep -c "smbus_ioport_writeb \[0x0002\] <- val=0x$v" "$RUN/trace.log" || true)
    [ "$n" = 5 ] || fail "$n of 5 writes of $v to the control register"
  done
}
