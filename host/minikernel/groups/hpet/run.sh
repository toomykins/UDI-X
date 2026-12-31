# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The kernel has the 8259 only, so a timer needs a line below 16. q35 offers
# line 8 to the timers, pc only line 2, unless hpet-intcap says otherwise.
#
#   (plain)  q35, three timers on line 8, which is also the clock chip's
#   eight    q35, eight timers that can also send messages, some of them left on
#   pc       pc, three timers on line 5
#   noline   pc as it is: no timer can interrupt
#   legacy   the kernel's own clock is timer 0
#   absent   q35 without an HPET
LINE=8
DRIVE=drive.py
case $VARIANT in
  "") MACHINE=q35 N=3 ;;
  eight) MACHINE=q35 N=8 DEV="-global hpet.timers=8 -global hpet.msi=on" ;;
  pc) N=3 LINE=5 DEV="-global hpet.hpet-intcap=0x24" ;;
  noline) N=3 ;;
  legacy) MACHINE=q35 ;;
  absent) MACHINE=q35,hpet=off ;;
esac

verify() {
  want "^isa 5043:0103 reg0 mem fed00000\+400 irq $LINE\$" "declaration of the HPET"
  case $VARIANT in
    legacy)
      bindings udi_hpet 0
      count "^udi_hpet: bind failed: in use as the system's clock\$" 4 "refusals"
      result 2
      return ;;
    absent)
      bindings udi_hpet 0
      count "^udi_hpet: bind failed: no such timer\$" 4 "refusals"
      result 1
      return ;;
  esac
  bindings udi_hpet 1
  bindings giomap 1
  want "^udi: bound udi_hpet +#0 to isa 5043:0103\$" "binding to the HPET"
  if [ "$VARIANT" = noline ]; then
    want "^udi_hpet: 3 timers, 0 on interrupt 8, 64-bit counter, 10000000 fs\$" "timers from the driver"
    result 3
    return
  fi
  want "^udi_hpet: $N timers, $N on interrupt $LINE, 64-bit counter, 10000000 fs\$" "timers from the driver"
  case $VARIANT in
    eight) result 16; want "^hpet: firmware's timers: message 5afe5afe, status 40\$" "timers left on" ;;
    pc) result 14 ;;
    *) result 15 ;;
  esac
  # The driver counts the interrupts that it took. Those of the clock chip on
  # the same line must not be among them.
  all=$(sed -n "s/^hpet: \([0-9]*\) interrupts on line $LINE\$/\1/p" "$RUN/log")
  clock=$(sed -n "s/^hpet: the clock had \([0-9]*\) interrupts\$/\1/p" "$RUN/log")
  took=$(sed -n "s/^udi_hpet: unbound after \([0-9]*\) interrupts\$/\1/p" "$RUN/log" | awk '{ n += $1 } END { print n + 0 }')
  [ "$took" -gt 0 ] && [ "$took" -le "$((${all:-0} - ${clock:-0}))" ] ||
    fail "the driver took $took of $all interrupts, ${clock:-0} of them the clock's"
}
