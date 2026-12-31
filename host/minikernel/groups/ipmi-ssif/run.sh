# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The simulated BMC on ICH9, or ipmi_bmc.py on PIIX4.
[ "$VARIANT" = outside ] || MACHINE=${MK_MACHINE:-q35}
FRU=2048
if [ "$VARIANT" = outside ]; then
  DRIVE=../common/ipmi_bmc.py
  DEV="-chardev socket,id=wire,path=bmc,server=on,wait=off"
  DEV="$DEV -device ipmi-bmc-extern,id=bmc,chardev=wire"
elif [ "$VARIANT" = strict ]; then
  DEV=				# the BMCs are in the guest: strictbmc.c
else
  DEV="-device ipmi-bmc-sim,id=bmc,mfg_id=0x1a2b3c,product_id=0x4d5e"
  DEV="$DEV,guid=00112233-4455-6677-8899-aabbccddee11"
  DEV="$DEV,frudatafile=fru,fruareasize=$FRU"
fi
[ "$VARIANT" = strict ] || DEV="$DEV -device smbus-ipmi,bmc=bmc,address=0x10"
[ "$VARIANT" != badfru ] || GUEST_FAILS=1

prepare() {
  pattern 11 $FRU > "$RUN/fru"
  if [ "$VARIANT" = badfru ]; then
    # One bit in the last byte, to show that the guest compares all of them.
    python3 -I - "$RUN/fru" <<'EOF'
import sys
with open(sys.argv[1], "r+b") as f:
    f.seek(-1, 2)
    byte = f.read(1)[0]
    f.seek(-1, 2)
    f.write(bytes([byte ^ 0x10]))
EOF
  fi
  keep "$RUN/fru"
}

verify() {
  bindings udi_i801 1
  if [ "$VARIANT" = strict ]; then
    result 7
    bindings strictbmc 3
    bindings udi_ssif 3
    want "^udi_ssif: address 20: ready, requests of up to 32 bytes\$" "limit without the command"
    want "^udi_ssif: address 21: ready, requests of up to 64 bytes\$" "limit of two blocks"
    want "^udi_ssif: address 22: ready, requests of up to 254 bytes\$" "limit of many blocks"
    # one for each kind of damage and one for the timeout
    count "^udi_ssif: late response dropped\$" 6 "late responses"
    return
  fi
  bindings i2cbus 1
  unchanged "$RUN/fru"
  if [ "$VARIANT" = absent ]; then
    result 1
    count "^udi_ssif: bind failed: no BMC at address 11\$" 10 "refusals"
    reject "bound udi_ssif" "binding"
    return
  fi
  bindings udi_ssif 1
  bindings giomap 1
  want "^udi_ssif: address 10: ready, requests of up to 254 bytes\$" "capabilities"
  if [ "$VARIANT" = outside ]; then
    result 5
    want "^udi_i801: PIIX4, polled\$" "PIIX4"
    want "^udi_ssif: device 20, IPMI 2\.0, maker 030201, product 0504\$" "device ID"
    count "^udi_ssif: late response dropped\$" 1 "late response"
    return
  fi
  want "^udi_i801: ICH9, interrupts\$" "ICH9 with interrupts"
  want "^udi_ssif: device 20, IPMI 2\.0, maker 1a2b3c, product 4d5e\$" "device ID"
  reject "^udi_ssif: (no response|damaged|[0-9]+ bytes)" "failed transfer"
  if [ "$VARIANT" = badfru ]; then
    result 1
    want "^FAIL: ssif FRU byte 2047 " "report of the changed byte"
  else
    result 8
  fi
}
