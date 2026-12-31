# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Three devices that take different sets of events. The default set is 3 in
# QEMU 8.2 and 7 since 9.1, so all are explicit. The trace has every register write with its
# address, which the QMP events lack.
case $MACHINE in virt*|*q35*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
TRACE="-trace memory_region_ops_write -d guest_errors -D $RUN/qemu.log"
case $VARIANT in
  none)   DEV="$TRACE -device pvpanic-pci,bus=$BUS,addr=5.0,events=0" ;;
  absent) DEV="$TRACE -device pvpanic-pci,bus=$BUS,addr=5.0,events=255" ;;
  *)
    DEV="$TRACE -device pvpanic-pci,bus=$BUS,addr=5.0,events=3"
    DEV="$DEV -device pvpanic-pci,bus=$BUS,addr=6.0,events=2"
    DEV="$DEV -device pvpanic-pci,bus=$BUS,addr=7.0,events=7"
    DRIVE=drive.py
    ;;
esac

# writes <device>...: exactly these reached the registers, as <slot>:<value>
writes() {
  # shellcheck disable=SC2046
  got=$(awk '
    FNR == NR {
      if ($1 == "pci" && $3 == "1b36:0011")
        for (i = 4; i < NF; i++)
          if ($i == "bar0") { sub(/\+.*/, "", $(i + 2)); slot[$(i + 2)] = substr($2, 5, 1) }
      next
    }
    /memory_region_ops_write/ && /pvpanic/ {
      for (i = 1; i < NF; i++) {
        if ($i == "addr") { addr = $(i + 1); sub(/^0x/, "", addr) }
        if ($i == "value") { value = $(i + 1); sub(/^0x/, "", value) }
      }
      printf "%s%s:%s", sep, addr in slot ? slot[addr] : addr, value
      sep = " "
    }' "$RUN/log" "$RUN/qemu.log")
  [ "$got" = "$*" ] || fail "register writes '$got', expected '$*'"
}

verify() {
  if [ -n "$VARIANT" ]; then
    bindings udi_pvpanic 0
    bindings giomap 0
    case $VARIANT in none) bits=00 ;; *) bits=ff ;; esac
    count "^udi_pvpanic: no usable device: status 0, events $bits\$" 3 "refusals by the driver"
    writes
    result 1
    return
  fi
  bindings udi_pvpanic 3
  bindings giomap 3
  if grep -q '^SKIP: pvpanic shutdown' "$RUN/log"; then
    shutdown= passes=8
  else
    shutdown=7:4 passes=9
    grep -q "pvpanic: unknown event 0x4" "$RUN/qemu.log" ||
      fail "QEMU did not see the shutdown event"
  fi
  # shellcheck disable=SC2086
  writes 5:2 6:2 5:1 7:1 5:1 $shutdown \
    5:2 5:1 5:2 5:1 5:2 5:1 5:2 5:1 5:2 5:1 5:2 5:1 5:2 5:2 6:2 7:2
  result $passes
}
