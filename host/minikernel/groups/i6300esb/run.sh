# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# With the action "none" QEMU sends a WATCHDOG event for each expiry and the
# guest goes on with the next check. Only the reset variant lets it reset.
MODEL="-device i6300esb"
DRIVE=drive.py
case $VARIANT in
  reset)		# undoes the launcher's -no-reboot
    DEV="-action watchdog=reset,reboot=reset $MODEL" N=1 ;;
  locked)
    DEV="-action watchdog=none $MODEL $MODEL" N=2 ;;
  unpatted)		# the same checks, but the guest forgets the pings
    DEV="-action watchdog=none $MODEL $MODEL $MODEL" N=3 GUEST_FAILS=1 ;;
  *)
    DEV="-action watchdog=none $MODEL $MODEL $MODEL" N=3 ;;
esac

verify() {
  case $VARIANT in
    reset)		# four boots, one result
      count "^mk: group i6300esb, variant reset\$" 4 "boots"
      count "^udi_i6300esb: stopped, caused the last reset\$" 2 "boots after an expiry"
      count "^udi_i6300esb: stopped\$" 2 "other boots"
      count "^udi: bound udi_i6300esb +#0 to pci " 4 "bindings"
      result 1
      return ;;
    locked)
      result 4
      count "^udi_i6300esb: left running, locked\$" 1 "locked timers"
      count "^udi_i6300esb: suspend or resume failed: " 1 "refused suspends"
      count "^udi_i6300esb: request failed: " 1 "failed requests" ;;
    unpatted)
      result 5
      want "^FAIL: i6300esb patting: expired after " "report of the expiry" ;;
    *)
      result 15
      count "^udi_i6300esb: left running\$" 1 "timers left running by the firmware"
      reject "^udi_i6300esb: .* failed: " "failure in the driver"
      count "^udi_i6300esb: unbound, stopped\$" 2 "stopped timers at unbind"
      count "^udi_i6300esb: unbound, left running\$" 1 "running timers at unbind" ;;
  esac
  bindings udi_i6300esb "$N"
  bindings wdtmap "$N"
}
