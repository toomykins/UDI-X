# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
DRIVE=../uhci/drive.py
stick() { DEV="$DEV -device usb-storage,id=disk$1,drive=d$1,bus=$2,port=$3"; }

if [ "$VARIANT" = ich9 ]; then
  # Both halves of the ICH9's USB: an EHCI with six ports and three UHCI
  # companions with two each, in the functions of the real chipset. The q35
  # board makes the first half itself. Every root port has two owners: the
  # EHCI takes disks 10 and 11, and gives the full-speed hubs, which have disks
  # 12 to 17, to the companions.
  if [ "$ARCH" = x86_64 ]; then
    MACHINE=q35,usb=on
    A=usb-bus.0
  else
    A=ea.0
    DEV="-device ich9-usb-ehci1,id=ea,bus=pcie.0,addr=1d.7,multifunction=on"
    for k in 1 2 3; do
      DEV="$DEV -device ich9-usb-uhci$k,bus=pcie.0,addr=1d.$((k - 1)),multifunction=on"
      DEV="$DEV,masterbus=ea.0,firstport=$((2 * k - 2))"
    done
  fi
  B=eb.0
  DEV="$DEV -device ich9-usb-ehci2,id=eb,bus=pcie.0,addr=1a.7,multifunction=on"
  for k in 4 5 6; do
    DEV="$DEV -device ich9-usb-uhci$k,bus=pcie.0,addr=1a.$((k - 4)),multifunction=on"
    DEV="$DEV,masterbus=eb.0,firstport=$((2 * k - 8))"
  done
  DISKS="10 11 12 13 14 15 16 17 18"
  for t in $DISKS; do DEV="$DEV -drive file=$RUN/disk$t.img,format=raw,if=none,id=d$t"; done
  stick 10 $A 1
  stick 11 $B 1
  for t in 12 13 14 15 16 17; do
    case $t in 12|13|14) bus=$A port=$((2 * t - 22)) ;; *) bus=$B port=$((2 * t - 28)) ;; esac
    DEV="$DEV -device usb-hub,id=hub$t,bus=$bus,port=$port"
    stick $t $bus $port.1
  done
  # Full-speed versions. Port 3 of the first bus is for hot-plug.
  DEV="$DEV -device usb-kbd,usb_version=1,bus=$A,port=5"
  DEV="$DEV -device usb-mouse,usb_version=1,bus=$B,port=5 -netdev user,id=n1"
  # Where drive.py plugs things in
  DEV="$DEV -fw_cfg name=opt/org.udi-x/bus,string=$A"
else
  # EHCIs without companions.
  case $MACHINE in virt*) BUS=pcie.0 ;; *) BUS=pci.0 ;; esac
  DEV="-device usb-ehci,id=ea,bus=$BUS,addr=4 -device ich9-usb-ehci2,id=eb,bus=$BUS,addr=5"
  DISKS="10 11 12"
  for t in $DISKS; do DEV="$DEV -drive file=$RUN/disk$t.img,format=raw,if=none,id=d$t"; done
  stick 10 ea.0 1
  stick 11 eb.0 6
  DEV="$DEV -device usb-kbd,bus=ea.0,port=2 -device usb-mouse,bus=eb.0,port=3"
fi
[ "$VARIANT" != badimage ] || GUEST_FAILS=1

prepare() {
  for t in $DISKS; do
    disk $t 1024
    keep "$RUN/disk$t.img"
  done
  # One wrong byte on disk 11: the guest has to notice.
  [ "$VARIANT" != badimage ] ||
    printf '!' | dd of="$RUN/disk11.img" bs=1 seek=$((777 * 512 + 300)) conv=notrunc 2>/dev/null
}

verify() {
  if [ "$VARIANT" = ich9 ]; then
    bindings udi_ehci 2
    bindings udi_uhci 6
    bindings umass 8
    count "^ehci: .* 6 ports, 3 companion " 2 "EHCIs with three companions"
    # Not counted: a hub shows up twice if its UHCI is bound before the EHCI.
    want "^usbd: port 2: hub, 8 ports\$" "full-speed hub on a companion"
    want "^usbd: port 2\.1: full speed device 46f4:0001 " "disk behind a hub"
    count "^usbd: port 1: full speed device 0525:a4a2 " 2 "handovers of the network device"
    count "^usbd: port 3: high speed device 46f4:0001 " 1 "high-speed disk in the same port"
    result 17
    return
  fi
  bindings udi_ehci 2
  bindings umass 2
  if [ "$VARIANT" = badimage ]; then
    result 2
    want "^FAIL: disk 11: sector 777, byte 300 " "report of the wrong byte"
    return
  fi
  count "^usbd: port [0-9]: high speed device 46f4:0001 " 3 "high-speed disks"
  count "^usbd: port [0-9]: high speed device 0627:0001 " 2 "high-speed keyboard and mouse"
  result 9
}
