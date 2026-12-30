# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# Most boots have one controller on a Unix socket, where drive.py is the other
# station. early and late have the whole family, each on its own user network.
case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
MODELS=${VARIANT:-i82559c} WIRE=1
case $VARIANT in
  early) WIRE= MODELS="i82557a i82557b i82557c i82558a i82558b" ;;
  late) WIRE= MODELS="i82559a i82559b i82559c i82559er i82550 i82551 i82562 i82801" ;;
  corrupt) MODELS=i82559c GUEST_FAILS=1 ;;
esac
N=0
for m in $MODELS; do
  if [ -n "$WIRE" ]; then
    DEV="-netdev stream,id=n0,server=on,addr.type=unix,addr.path=$RUN/net"
    DRIVE=drive.py
  else
    DEV="$DEV -netdev user,id=n$N,restrict=on"
  fi
  # Slots 8 to 15: they share the interrupt lines.
  DEV="$DEV -device $m,netdev=n$N,bus=$BUS,addr=$(printf %x $((8 + N))).0,mac=52:54:00:12:34:$((60 + N))"
  N=$((N + 1))
done
prepare() { rm -f "$RUN/net"; }

# model <PCI IDs> <revision>: the driver found this one
model() { want "^udi_i8255x: $1 revision $2\$" "$1 revision $2"; }

verify() {
  bindings udi_i8255x $N
  bindings netmap $N
  count '^udi_i8255x: 52:54:00:12:34:6[0-9], PHY 1, 64 word EEPROM$' $N "station addresses"
  reject '^udi_i8255x: bind failed' "bind failure"
  for m in $MODELS; do
    case $m in
      i82557a) model 8086:1229 1 ;;
      i82557b) model 8086:1229 2 ;;
      i82557c) model 8086:1229 3 ;;
      i82558a) model 8086:1229 4 ;;
      i82558b) model 8086:1229 5 ;;
      i82559a) model 8086:1229 6 ;;
      i82559b) model 8086:1229 7 ;;
      i82559c) model 8086:1229 12 ;;
      i82559er) model 8086:1209 9 ;;
      i82550) model 8086:1209 14 ;;
      i82551) model 8086:1209 15 ;;
      i82562) model 8086:1209 14 ;;
      i82801) model 8086:2449 3 ;;
    esac
  done
  if [ "$VARIANT" = corrupt ]; then
    result 1
    want '^FAIL: receive: frame 1, byte 77 ' "report of the damaged byte"
    return
  fi
  if [ -z "$WIRE" ]; then
    result $((N + 1))
    count '^PASS: 8086:.* ARP and ICMP echo, [1-9][0-9]* interrupts$' $N "answers from the gateway"
    reject '^udi_i8255x: .*, resetting$' "reset"
    count '^udi_i8255x: unbound, .* 0 resets$' $N "driver unbinds"
    return
  fi
  result 13
  count '^PASS: (transmit|receive): .* [1-9][0-9]* interrupts$' 2 "transfers with interrupts"
  count '^udi_i8255x: reset requested, resetting$' 1 "requested reset"
  count '^udi_i8255x: transmit timed out, resetting$' 1 "transmit timeout"
  want '^udi_i8255x: setup timed out, resetting$' "setup timeout"
  want '^udi_i8255x: the chip does not answer, resetting$' "report of the missing chip"
  count '^udi_i8255x: unbound, .* interrupts, [1-9][0-9]* resets$' 1 "driver unbind"
}
