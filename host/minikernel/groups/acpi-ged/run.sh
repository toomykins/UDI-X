# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# x86-64: the board microvm, whose device has sleep control.
#
# Arm: virt has the device only if there is firmware. A page of zeroes serves,
# as the loader device starts the kernel. This also has memory slots, and
# QEMU's device tree gets a node for the device.
DRIVE=drive.py
if [ "$ARCH" = x86_64 ]; then
  MACHINE=microvm,acpi=on
else
  MACHINE=$MACHINE,nvdimm=on
  SLOTS="-m slots=1,maxmem=512M"	# more does not fit below 4 GiB
  DEV="$SLOTS -bios firmware -dtb ged.dtb -device loader,file=$IMAGE,cpu-num=0"
fi

prepare() {
  [ "$ARCH" = arm64 ] || return 0
  head -c 4096 /dev/zero > "$RUN/firmware"
  # shellcheck disable=SC2086
  "$QEMU" -M "$MACHINE,dumpdtb=$RUN/qemu.dtb" -m 256M $SLOTS $OPTIONS -bios "$RUN/firmware" \
    -display none -net none > /dev/null
  python3 -I "$G/add_node.py" "$RUN/qemu.dtb" "$RUN/ged.dtb"
}

verify() {
  bindings ged 1
  if [ "$ARCH" = x86_64 ]; then
    bindings giomap 2
    want "^isa 5043:ac13 reg0 mem fea00000\+4 reg1 mem fea00200\+3 irq 9\$" "device of the board"
    want "^udi_ged: events, power\$" "driver bind"
  else
    bindings giomap 1
    want "^plat ged@9080000 qemu,acpi-ged reg0 9080000\+4 reg1 9070000\+18 irq [0-9]+ \(edge 41\)\$" \
      "device from the device tree"
    want "^udi_ged: events, memory slots\$" "driver bind"
  fi
  if [ "$VARIANT" = silent ]; then
    result 0
    return
  fi
  want "^udi_ged: unbound after [1-9][0-9]* interrupts\$" "driver unbind"
  case $ARCH in
    x86_64) count "^mk: minikernel " 3 "starts of the kernel"; result 5 ;;
    *) result 9 ;;
  esac
}
[ "$VARIANT" != silent ] || GUEST_FAILS=1
