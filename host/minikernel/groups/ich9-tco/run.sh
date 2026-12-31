# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The watchdog's action is "none": QEMU sends the WATCHDOG event and the guest
# goes on with the next check. Only the reset variant lets it reset.
MACHINE=q35
DEV="-action watchdog=none"
DRIVE=drive.py
case $VARIANT in
  reset)		# undoes the launcher's -no-reboot
    DEV="-action watchdog=reset,reboot=reset" ;;
  noreboot)		# QEMU's strap: the timer runs out, but nothing happens
    DEV="$DEV -global ICH9-LPC.noreboot=on" GUEST_FAILS=1 ;;
  absent)
    DEV="$DEV -global ICH9-LPC.enable_tco=off" ;;
  strap)
    DEV="$DEV -device pci-testdev,romfile=$RUN/strap.rom" ;;
esac

# 32 KiB without an option ROM signature. The word at 3410h is 00000020.
prepare() {
  [ "$VARIANT" != strap ] || python3 -I -c '
import sys
rom = bytearray(32768)
rom[0x3410] = 0x20
open(sys.argv[1], "wb").write(rom)' "$RUN/strap.rom"
}

verify() {
  case $VARIANT in
    reset)		# two boots, one result
      count "^udi: bound udi_itco +#0 to pci 00:1f\.0\$" 2 "bindings in two boots"
      count "^mk: group ich9-tco, variant reset\$" 2 "boots"
      result 1
      return ;;
    noreboot)
      result 5
      want "^FAIL: tco expiry: the watchdog did not fire\$" "report of the missing expiry" ;;
    strap)
      result 1
      count "^udi_itco: request [15] failed: .* GCS 00000020\$" 2 "requests failed by the strap" ;;
    absent)
      result 1
      count "^udi_itco: bind failed: no TCO timer\$" 1 "refusals of a board without the timer"
      bindings udi_itco 0
      return ;;
    rebind)
      result 3
      for why in "the ACPI I/O window is off" "the chipset window is off" "no TCO timer"; do
        count "^udi_itco: bind failed: $why\$" 2 "refusals because $why"
      done ;;
    *) result 9 ;;
  esac
  bindings udi_itco 1
  bindings tcomap 1
}
