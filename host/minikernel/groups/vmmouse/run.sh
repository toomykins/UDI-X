# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
VERSION=6 TYPE=2			# what the port says unless told otherwise
case $VARIANT in
pc)	# The default machine, which has the port without being asked.
	;;
none)	# The same machine without the port. The driver must refuse it.
	MACHINE=pc,vmport=off ;;
wrong)	# drive.py moves to another place than it says. The guest has to
	# notice, which shows that its comparison can fail.
	GUEST_FAILS=1 ;;
*)	MACHINE=q35,vmport=on VERSION=17 TYPE=4
	DEV="-global vmport.vmware-vmx-version=17 -global vmport.vmware-vmx-type=4" ;;
esac
[ "$VARIANT" = none ] || DRIVE=drive.py

verify() {
  want "^isa 5043:5658 reg0 io 5658\+1\$" "declaration of the port"
  bindings inputmap 2
  if [ "$VARIANT" = none ]; then
    bindings udi_vmmouse 0
    want "^udi_vmmouse: no VMware backdoor: status 0, EAX ffffffff, EBX 00000000\$" "refusal"
    result 1
    return
  fi
  bindings udi_vmmouse 1
  bindings vmmap 1
  want "^udi: bound udi_vmmouse +#0 to isa 5043:5658\$" "binding to the port"
  want "^udi_vmmouse: backdoor version $VERSION, product type $TYPE\$" "version of the port"
  if [ "$VARIANT" = wrong ]; then
    result 1
    want "^FAIL: pointer one unit off 0: " "report of the wrong position"
    return
  fi
  result 18
  count "^udi_vmmouse: device error, status 0000000f\$" 1 "report of a queue out of step"
  count "^udi_vmmouse: device error, status ffff0400\$" 1 "report of a disabled device"
  count "^udi_vmmouse: device error" 2 "device errors"
}
