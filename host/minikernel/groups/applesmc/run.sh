# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The 64 characters of the osk option are what the guest reads back through the
# driver. They are random hexadecimal digits, new in each run, and no key of
# Apple's. The guest gets its own copy through fw_cfg to compare.
[ "$VARIANT" = pc ] || MACHINE=${MK_MACHINE:-q35}
TEXT=$(od -An -v -N32 -tx1 /dev/urandom | tr -d ' \n')
GIVEN=$TEXT
DEV="-device isa-applesmc,osk=$TEXT"
case $VARIANT in
  moved)  DEV="$DEV,iobase=0x340" ;;
  # QEMU falls back to a text of its own, which test.c knows.
  defaultkey) DEV="-device isa-applesmc" ;;
  # The last character differs, so that the guest has to report it.
  badkey) GIVEN=${TEXT%?}x GUEST_FAILS=1 ;;
  absent) DEV= ;;
esac
DEV="$DEV -fw_cfg name=opt/org.udi-x/text,string=$GIVEN"

verify() {
  if [ "$VARIANT" = absent ]; then
    bindings udi_applesmc 0
    bindings giomap 0
    count "^udi_applesmc: no SMC: status a\$" 3 "refusals"
    reject "^udi_applesmc: SMC revision" "report of a controller"
    result 1
    return
  fi
  bindings udi_applesmc 1
  bindings giomap 1
  want "^udi_applesmc: SMC revision 1\.13f3\$" "report of the revision"
  if [ "$VARIANT" = badkey ]; then
    want "^FAIL: applesmc: byte 63 of the text is " "report of the changed character"
    result 0
    return
  fi
  case $VARIANT in
    moved) want "^isa 4150:0001 reg0 io 340\+20\$" "declaration at 0x340" ;;
    *)     want "^isa 4150:0001 reg0 io 300\+20\$" "declaration at 0x300" ;;
  esac
  # three commands that the test leaves open, the one that timed out, and one
  # before the driver is loaded
  count "^udi_applesmc: ending a foreign command\$" 5 "repairs"
  count "^udi_applesmc: timeout, status 0c\$" 1 "timeouts"
  result 11
}
