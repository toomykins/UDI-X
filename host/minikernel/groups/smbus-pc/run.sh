# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The boards bring the controller and eight smbus-eeproms, all zero. QEMU
# writes what happens on the bus to trace.log, which drive.py reads. The BMC's
# device ID is 20h: QEMU ignores its device_id property.
DEV="-device i2c-echo,address=0x42"
DEV="$DEV -device ipmi-bmc-sim,id=bmc,device_rev=3,fwrev1=0x12"
DEV="$DEV,fwrev2=0x34,ipmi_version=2,mfg_id=0xc1b2a3,product_id=0xd4e5"
DEV="$DEV -device smbus-ipmi,bmc=bmc,address=0x10"
DEV="$DEV -trace smbus_transaction -trace smbus_ioport_writeb -trace i2c_* -D $RUN/trace.log"
DRIVE=drive.py
case $VARIANT in
  q35|smi) MACHINE=q35 ;;
  corrupt) GUEST_FAILS=1 ;;	# drive.py puts one wrong byte in an EEPROM
esac
prepare() { rm -f "$RUN/trace.log"; }

verify() {
  bindings udi_i801 1
  bindings giomap 1
  if [ "$VARIANT" = corrupt ]; then
    result 1
    want "^FAIL: smbus: EEPROM 53 byte 200 is " "report of the wrong byte"
    return
  fi
  want "^PASS: smbus: BMC says 1c0100 2003 1234 02 07 a3b2c1 e5d4\$" "BMC identity from the command line"
  case $VARIANT in
    q35)
      result 15
      want "^udi_i801: ICH9, interrupts\$" "ICH9 with interrupts"
      want "^PASS: smbus: 112 addresses, 10 slaves, 112 interrupts\$" "interrupts during the scan"
      count "^udi_i801: finished without an interrupt\$" 4 "transfers rescued by the timer"
      count "^udi_i801: the registers are gone\$" 1 "missing registers"
      want "^udi_i801: unbound after [1-9][0-9]* interrupts\$" "driver unbind" ;;
    smi)
      result 12
      want "^udi_i801: ICH9, polled\$" "polled ICH9"
      want "^udi_i801: unbound after 0 interrupts\$" "driver unbind" ;;
    *)
      result 11
      want "^udi_i801: PIIX4, polled\$" "polled PIIX4"
      want "^udi_i801: unbound after 0 interrupts\$" "driver unbind" ;;
  esac
  reject "timed out" "timeout"
}
