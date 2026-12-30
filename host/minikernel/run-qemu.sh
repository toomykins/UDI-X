#!/bin/sh
# host/minikernel/run-qemu.sh -- boot one minikernel device group and check it.
#
#   host/minikernel/run-qemu.sh [all|virtio|em|ahci|nvme|viorng|usb|usb-ehci|usb-uhci|usb-ohci|vioinput|viotablet]
#                                                                (default: all)
#
# Both guests use PCI virtio-blk, virtio-net, e1000 and ICH9 AHCI.
# x86-64 uses SeaBIOS and multiboot. MK_ARCH=rv64 uses virt in M-mode.
# Each NIC has its own user network. Check both raw disk images after
# shutdown as well as guest exit status and per-device test results.
#
# Copyright (c) 2026 the UDI-X port authors.
# SPDX-License-Identifier: BSD-2-Clause
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
R=$(cd "$HERE/../.." && pwd)
case ${MK_ARCH:-x86_64} in
  x86_64)
    OUT=${MK_OUT:-$R/build/minikernel}
    QEMU=qemu-system-x86_64
    MACHINE=${MK_MACHINE:-pc}
    OPTIONS="-device isa-debug-exit,iobase=0xf4,iosize=1"
    IMAGE=$OUT/mk.bin
    SUCCESS=1 ;;
  rv64)
    OUT=${MK_OUT:-$R/build/minikernel-rv64}
    QEMU=qemu-system-riscv64
    MACHINE=virt
    OPTIONS="-bios none -smp 1"
    IMAGE=$OUT/mk.elf
    SUCCESS=0 ;;
  *) echo "MK_ARCH must be x86_64 or rv64" >&2; exit 2 ;;
esac
SET=${1:-all}
case "$SET" in
  all|virtio|em|ahci|nvme|viorng|usb|usb-ehci|usb-uhci|usb-ohci|vioinput|viotablet) ;;
  *) echo "usage: $0 [all|virtio|em|ahci|nvme|viorng|usb|usb-ehci|usb-uhci|usb-ohci|vioinput|viotablet]" >&2; exit 2 ;;
esac
[ -f "$IMAGE" ] || "$HERE/build.sh"
RUN=$OUT/run-$SET; mkdir -p "$RUN"
rm -f "$RUN/boot.log" "$RUN/disk1.img" "$RUN/disk2.img"
DEV= NDISK=0 NNIC=0
disk() { python3 -I "$HERE/disk_image.py" make "$RUN/disk$1.img" "$1" "${2:-2048}"; NDISK=$((NDISK + 1)); }
case $SET in usb*)
  # The guest uses a read-only mapper path and a separate boot for hot-plug.
  disk 3
  disk 4 ;;
esac
case $SET in usb*|vioinput|viotablet)
  exec timeout "${MK_TIMEOUT:-120}" python3 -I "$HERE/run_qmp.py" "$SET" "$RUN" "$SUCCESS" \
    "$QEMU" -M "$MACHINE" -m 256M -display none -no-reboot $OPTIONS -net none -kernel "$IMAGE" ;;
esac
if [ "$SET" = nvme ]; then
  # Separate read-only boot. Namespace IDs run against the tag order: the
  # guest has to go by contents and capacity.
  disk 5 2048
  disk 6 3072
  DEV="-device nvme,id=nvme0,serial=MKNVME"
  nsid=2
  for t in 5 6; do
    cp "$RUN/disk$t.img" "$RUN/disk$t.orig"
    DEV="$DEV -drive file=$RUN/disk$t.img,format=raw,if=none,readonly=on,id=ns$t"
    DEV="$DEV -device nvme-ns,drive=ns$t,bus=nvme0,nsid=$nsid"
    nsid=$((nsid - 1))
  done
fi
if [ "$SET" = viorng ]; then
  # A regular file of known bytes backs the device. The guest computes the
  # same bytes (source() in kernel/rng.c) and checks every read against them.
  rm -f "$RUN/source.bin"
  python3 -I - "$RUN/source.bin" <<'EOF'
import sys

def source(i):
    i = i * 2654435761 & 0xFFFFFFFF
    i ^= i >> 15
    return (i * 2246822507 & 0xFFFFFFFF) >> 24

with open(sys.argv[1], "xb") as f:
    f.write(bytes(source(i) for i in range(256 * 1024)))
EOF
  DEV="-object rng-random,id=rng0,filename=$RUN/source.bin -device virtio-rng-pci,rng=rng0"
fi
case $SET in all|virtio)
  disk 1
  DEV="$DEV -drive file=$RUN/disk1.img,format=raw,if=none,id=vd -device virtio-blk-pci,drive=vd"
  DEV="$DEV -netdev user,id=n1 -device virtio-net-pci,netdev=n1,romfile="
  NNIC=$((NNIC + 1)) ;; esac
case $SET in all|em)
  DEV="$DEV -netdev user,id=n2 -device ${MK_EM_MODEL:-e1000},netdev=n2,romfile="
  NNIC=$((NNIC + 1)) ;; esac
case $SET in all|ahci)
  disk 2
  DEV="$DEV -device ich9-ahci,id=ahci -drive file=$RUN/disk2.img,format=raw,if=none,id=sd"
  DEV="$DEV -device ide-hd,drive=sd,bus=ahci.0" ;; esac
QRC=0
# shellcheck disable=SC2086
timeout "${MK_TIMEOUT:-120}" "$QEMU" -M "$MACHINE" -m 256M -display none -no-reboot \
  -serial file:"$RUN/boot.log" $OPTIONS \
  -net none $DEV -kernel "$IMAGE" || QRC=$?
[ -s "$RUN/boot.log" ] || { echo "FAIL: no guest log (QEMU exit $QRC)"; exit 1; }
cat "$RUN/boot.log"
rc=0
[ $QRC = "$SUCCESS" ] || { echo "FAIL: QEMU exit $QRC (expected $SUCCESS)"; rc=1; }
if grep -q '^FAIL' "$RUN/boot.log"; then rc=1; fi
if [ "$SET" = nvme ]; then
  tr -d '\r' < "$RUN/boot.log" | grep -qx "MK NVME RESULT: 7 passed, 0 failed" ||
    { echo "FAIL: no passing NVMe result"; rc=1; }
  for t in 5 6; do
    n=$(grep -c "^PASS: NVMe tag $t[ :]" "$RUN/boot.log" || true)
    [ "$n" = 3 ] || { echo "FAIL: namespace tag $t passed $n of 3 checks"; rc=1; }
    cmp "$RUN/disk$t.orig" "$RUN/disk$t.img" || { echo "FAIL: disk$t.img changed"; rc=1; }
  done
  [ "$rc" = 0 ] && echo "RUN-QEMU nvme: PASS (both read-only disks unchanged)" ||
    echo "RUN-QEMU nvme: FAIL"
  exit "$rc"
fi
if [ "$SET" = viorng ]; then
  tr -d '\r' < "$RUN/boot.log" | grep -qx "MK RNG RESULT: 6 passed, 0 failed" ||
    { echo "FAIL: no passing viorng result"; rc=1; }
  n=$(grep -c "^PASS: viorng round .* guards intact" "$RUN/boot.log" || true)
  [ "$n" = 3 ] || { echo "FAIL: $n of 3 viorng read rounds passed"; rc=1; }
  [ "$rc" = 0 ] && echo "RUN-QEMU viorng: PASS" || echo "RUN-QEMU viorng: FAIL"
  exit "$rc"
fi
grep -Eq "^MK RESULT: [1-9][0-9]* passed, 0 failed" "$RUN/boot.log" || { echo "FAIL: kernel reported failures"; rc=1; }
n=$(grep -c "^PASS: disk .*written, read back" "$RUN/boot.log" || true)
[ "$n" = $NDISK ] || { echo "FAIL: $n of $NDISK disks passed the write test"; rc=1; }
n=$(grep -c "^PASS: nic .*ARP + ICMP" "$RUN/boot.log" || true)
[ "$n" = $NNIC ] || { echo "FAIL: $n of $NNIC NICs exchanged packets"; rc=1; }
if [ "${MK_ARCH:-x86_64}" = rv64 ]; then
  # The root bus slots in these four configurations use distinct INTx lines.
  n=$(grep -Ec '^mk: IRQ (8|9|10|11): [1-9][0-9]* interrupts' "$RUN/boot.log" || true)
  [ "$n" = "$((NDISK + NNIC))" ] || { echo "FAIL: missing PCI interrupts ($n lines)"; rc=1; }
fi
rounds=$(grep -c '^mk: UDI heap .* after stress round ' "$RUN/boot.log" || true)
for img in "$RUN"/disk1.img "$RUN"/disk2.img; do
  [ -f "$img" ] || continue
  t=$(basename "$img" .img); t=${t#disk}
  python3 -I "$HERE/disk_image.py" check "$img" "$t" 2048 "$rounds" || rc=1
done
[ $rc = 0 ] && echo "RUN-QEMU $SET: PASS" || echo "RUN-QEMU $SET: FAIL"
exit $rc
