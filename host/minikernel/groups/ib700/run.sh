# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The ports are write-only, so drive.py takes QEMU's word for everything: the
# trace has each write to them and each expiry, with the time. With the action
# "none" the guest goes on after an expiry.
ACTION=watchdog=none BOOTS=1
[ "$VARIANT" != reset ] || ACTION=watchdog=reset,reboot=reset BOOTS=4
[ "$VARIANT" != unpatted ] || GUEST_FAILS=1	# the guest forgets the pings
DEV="-device ib700 -action $ACTION -msg timestamp=on -D trace.log"
DEV="$DEV -trace memory_region_ops_write -trace watchdog_perform_action"
DRIVE=drive.py

verify() {
  # 10 MB, most of it about other devices
  grep -E "name 'ib700'|watchdog_perform_action" "$RUN/trace.log" > "$RUN/ib700.log" ||
    fail "no access in the trace"
  rm -f "$RUN/trace.log"
  count "^isa 5043:1b70 reg0 io 441\+1 reg1 io 443\+1\$" $BOOTS "declarations of the ports"
  count "^udi: bound udi_ib700 +#0 to isa 5043:1b70\$" $BOOTS "bindings to the ports"
  bindings wdtmap $BOOTS
  reject "^udi_ib700: write failed" "failure in the driver"
  case $VARIANT in
    reset)		# four boots, one result
      count "^mk: group ib700, variant reset\$" 4 "boots"
      result 1 ;;
    unpatted)
      result 3
      want "^FAIL: ib700 patting: expired without pings\$" "report of the expiry" ;;
    left)
      result 2
      count "^udi_ib700: unbound, left running\$" 1 "running timers at unbind" ;;
    held)
      result 2
      count "^udi_ib700: unbound, stopped\$" 1 "stopped timers at unbind" ;;
    *)
      result 15
      count "^udi_ib700: unbound, stopped\$" 1 "stopped timers at unbind" ;;
  esac
}
