# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Each wire a, b, c is a Unix socket that drive.py holds. In the plain boot
# there are two switches: one with the wires a and b and QEMU's user network,
# and one with the wire c. The wide boot has one switch with 62 ports, of which
# 1, 32 and 62 have a wire, 33 has QEMU's user network and the others are in pairs.
case $MACHINE in
  virt*) BUS=pcie.0 ;;
  *) # x86_64 has two machines: the plain boots use pc.
    if [ "$VARIANT" = wide ]; then MACHINE=q35 BUS=pcie.0; else BUS=pci.0; fi ;;
esac
DRIVE=drive.py
for wire in a b c; do
  DEV="$DEV -netdev stream,id=$wire,server=on,addr.type=unix,addr.path=$RUN/$wire"
done
switch() {	# <name> <slot> <first address> <"netdev","netdev",...>
  printf ' -device {"driver":"rocker","name":"%s","bus":"%s","addr":"%s",' "$1" "$BUS" "$2"
  printf '"fp_start_macaddr":"%s","ports":[%s]}' "$3" "$4"
}
if [ "$VARIANT" = wide ]; then
  ports='"a"'
  for port in $(seq 2 62); do
    case $port in
      32) ports="$ports,\"b\"" ;;
      62) ports="$ports,\"c\"" ;;
      33) DEV="$DEV -netdev user,id=h33,restrict=on"
        ports="$ports,\"h33\"" ;;
      *)  # A hub for each two: 2 and 3, 4 and 5. Not for three: QEMU adds the
        # switch's VLAN tag to a frame in place, and the third port gets that.
        DEV="$DEV -netdev hubport,id=h$port,hubid=$((port / 2))"
        ports="$ports,\"h$port\"" ;;
    esac
  done
  DEV="$DEV$(switch sw1 5 52:54:00:3e:00:01 "$ports")"
else
  DEV="$DEV -netdev user,id=user0,restrict=on"
  DEV="$DEV$(switch sw1 5 52:54:00:10:00:01 '"a","b","user0"')"
  DEV="$DEV$(switch sw2 6 52:54:00:20:00:01 '"c"')"
fi
# drive.py damages one byte of a frame. The guest has to notice.
[ "$VARIANT" != corrupt ] || GUEST_FAILS=1

verify() {
  case $VARIANT in
    wide)
      bindings udi_rocker 1
      bindings netmap 62
      result 6
      reject "^udi_rocker: .*(reset|timeout|error)\$" "complaint of the driver"
      return ;;
    corrupt) result 2 ;;
    *) result 18 ;;
  esac
  bindings udi_rocker 2
  bindings netmap 4
  want "^udi_rocker: switch [0-9a-f]{16}, 3 ports\$" "first switch"
  want "^udi_rocker: switch [0-9a-f]{16}, 1 port\$" "second switch"
  for mac in 10:00:01 10:00:02 10:00:03 20:00:01; do
    want "^udi_rocker: port [123]: 52:54:00:$mac, 10000 Mb/s\$" "address $mac from the switch"
  done
  if [ "$VARIANT" = corrupt ]; then
    want "^FAIL: rocker receive a: frame 125, [0-9]+ bytes: byte 20 " "report of the damaged byte"
    return
  fi
  count "^udi_rocker: port 1: transmit timeout\$" 2 "transmit timeouts"
  count "^udi_rocker: the switch lost its settings\$" 1 "report of the reset switch"
  # The second time is the unbind without registers. They read as 0 on a PC, which
  # is what the disabled port has to have. The other machines give all ones.
  case $MACHINE in virt*) absent=2 ;; *) absent=1 ;; esac
  count "^udi_rocker: the switch does not answer\$" $absent "report of the absent switch"
  count "^udi_rocker: reset\$" 4 "resets"
  count "^udi_rocker: no reset, DMA memory lost\$" 1 "unbind without a reset"
  count "^udi_rocker: bind failed: not a Rocker switch\$" 6 "refusals of an absent switch"
}
