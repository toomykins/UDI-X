#!/bin/sh
# host/minikernel/run-qemu.sh -- boot one minikernel device group and check it.
#
#   host/minikernel/run-qemu.sh [group]    default group is all
#   See README.md for the devices and checks in each group, and
#   groups/README.md for the drop-in groups, which run-group.sh boots.
#
# All three guests use PCI virtio-blk, virtio-net, e1000 and ICH9 AHCI.
# x86-64 uses SeaBIOS and multiboot. RV64 and AArch64 boot directly on virt.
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
  arm64)
    OUT=${MK_OUT:-$R/build/minikernel-arm64}
    QEMU=qemu-system-aarch64
    MACHINE=virt,gic-version=2,highmem=off
    OPTIONS="-cpu cortex-a57 -smp 1"
    IMAGE=$OUT/mk.elf
    SUCCESS=0 ;;
  *) echo "MK_ARCH must be x86_64, rv64 or arm64" >&2; exit 2 ;;
esac
SET=${1:-all}
if [ -f "$HERE/groups/${SET%%.*}/coverage" ]; then
  . "$HERE/run-group.sh"
fi
case "$SET" in
  all|virtio|em|ahci|nvme|ramdisk|sdcard|partitions|gpt-backup) ;;
  ata|pc)
    # Both groups require the PC board with the PIIX chipset.
    [ "${MK_ARCH:-x86_64}" = x86_64 ] || { echo "group $SET needs MK_ARCH=x86_64" >&2; exit 2; }
    MACHINE=pc ;;
  viorng|vioinput|viotablet|bochs|viogpu|hda|vioserial|uart) ;;
  vioscsi|vioscsi-badimage|vioscsi-nodisk) ;;
  usb|usb-ehci|usb-uhci|usb-ohci|usb-net|usb-rndis) ;;
  *) echo "unknown group '$SET' (see host/minikernel/README.md)" >&2; exit 2 ;;
esac
if [ "$SET" = usb-rndis ]; then
  IMAGE=$OUT/mk-rndis.${IMAGE##*.}
fi
[ "$(cat "$OUT/status" 2>/dev/null)" = ok ] || "$HERE/build.sh"
RUN=$OUT/run-$SET; mkdir -p "$RUN"
rm -f "$RUN/boot.log" "$RUN/disk1.img" "$RUN/disk2.img"
DEV= NDISK=0 NNIC=0
if [ "$SET" = ramdisk ]; then
  DEV="-device pci-testdev,addr=6"
fi
disk() { python3 -I "$HERE/disk_image.py" make "$RUN/disk$1.img" "$1" "${2:-2048}"; NDISK=$((NDISK + 1)); }
case $SET in usb|usb-ehci|usb-uhci|usb-ohci)
  # The guest uses a read-only mapper path and a separate boot for hot-plug.
  disk 3
  disk 4 ;;
esac
runner=
case $SET in
  usb|usb-ehci|usb-uhci|usb-ohci|vioinput|viotablet|pc) runner=run_qmp.py ;;
  bochs|viogpu) runner=run_display.py ;;
  vioserial|uart) runner=run_serial.py ;;
esac
if [ -n "$runner" ]; then
  exec timeout "${MK_TIMEOUT:-120}" python3 -I "$HERE/$runner" "$SET" "$RUN" "$SUCCESS" \
    "$QEMU" -M "$MACHINE" -m 256M -display none -no-reboot $OPTIONS -net none -kernel "$IMAGE"
fi
if [ "$SET" = sdcard ]; then
  # tag:blocks as in kernel/sdcard.c: a 16 MiB SDSC and a sparse 4 GiB SDHC
  # card, one per controller. sd-card refuses read-only media, so each runs on
  # a temporary snapshot. Slots 4 and 5 are free on pc and virt.
  SDCARDS="7:32768 8:8388608"
  export TMPDIR="$RUN"
  case $MACHINE in virt|virt,*|*q35*) ROOT=pcie.0 ;; *) ROOT=pci.0 ;; esac
  slot=4
  for c in $SDCARDS; do
    t=${c%:*}
    rm -f "$RUN/sd$t.img"
    python3 -I "$HERE/sparse_image.py" make "$RUN/sd$t.img" sd "$t:512:${c#*:}"
    DEV="$DEV -device sdhci-pci,id=sdhc$t,addr=$slot"
    DEV="$DEV -drive file=$RUN/sd$t.img,format=raw,if=none,snapshot=on,id=sd$t"
    DEV="$DEV -device sd-card,drive=sd$t,bus=$ROOT/sdhc$t/sd-bus"
    slot=$((slot + 1))
  done
fi
case $SET in partitions|gpt-backup)
  # Tag 7 has an MBR, tag 8 a GPT. Two virtio disks select the partition test
  # and udi_sd in the guest (mk_partition_boot() in kernel/partitions.c).
  gpt=gpt
  [ "$SET" = partitions ] || gpt=gpt-backup
  rm -f "$RUN/disk7.img" "$RUN/disk8.img"
  python3 -I "$HERE/partition_image.py" make "$gpt" "$RUN/disk8.img"
  python3 -I "$HERE/partition_image.py" make mbr "$RUN/disk7.img"
  slot=4
  for t in 8 7; do
    cp "$RUN/disk$t.img" "$RUN/disk$t.orig"
    DEV="$DEV -drive file=$RUN/disk$t.img,format=raw,if=none,readonly=on,id=part$t"
    DEV="$DEV -device virtio-blk-pci,drive=part$t,addr=$slot"
    slot=$((slot + 1))
  done ;;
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
if [ "$SET" = ata ]; then
  # tag:block size:blocks as in kernel/ata.c. Disk 2 is sparse and just past
  # 128 GiB. The multiboot option selects the test. -nodefaults leaves
  # out QEMU's own CD drive. ide-hd refuses read-only media, so the disks
  # could be written: the contents are checked again after the run.
  ATADISKS="1:512:4099 2:512:268439555 3:2048:1031"
  DEV="-nodefaults -append mk=ata"
  for c in $ATADISKS; do
    t=${c%%:*}
    rm -f "$RUN/ata$t.img"
    python3 -I "$HERE/sparse_image.py" make "$RUN/ata$t.img" ata "$c"
  done
  for t in 1 2; do
    DEV="$DEV -drive file=$RUN/ata$t.img,format=raw,if=none,id=ata$t"
    DEV="$DEV -device ide-hd,drive=ata$t,bus=ide.0,unit=$((t - 1))"
  done
  DEV="$DEV -drive file=$RUN/ata3.img,format=raw,if=none,readonly=on,id=ata3"
  DEV="$DEV -device ide-cd,drive=ata3,bus=ide.1,unit=0 -device ide-cd,bus=ide.1,unit=1"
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
if [ "$SET" = hda ]; then
  # Drive the codec and guest from the same instruction clock. A pause on
  # a busy host must not consume samples while the guest cannot refill DMA.
  OPTIONS="$OPTIONS -icount shift=3,sleep=off"
  # An output-only codec plays into a WAV file. No host sound device is opened.
  rm -f "$RUN/hda.wav"
  DEV="-audiodev wav,id=wav0,path=$RUN/hda.wav,out.frequency=48000,out.channels=2,out.format=s16"
  DEV="$DEV -device ${MK_HDA_MODEL:-intel-hda},id=hda -device hda-output,bus=hda.0,audiodev=wav0"
fi
case $SET in vioscsi*)
  # Tag, size and identity as in kernel/vioscsi.c. The other two groups must
  # fail in the guest: one wrong byte in sector 3000, or no disk at all.
  # vioscsi-badimage has the modern PCI ID (1048), the others the transitional.
  DEV="-device virtio-scsi-pci,id=scsi0"
  [ "$SET" != vioscsi-badimage ] || DEV="$DEV,disable-legacy=on"
  if [ "$SET" != vioscsi-nodisk ]; then
    disk 9 4096
    [ "$SET" = vioscsi ] ||
      printf '!' | dd of="$RUN/disk9.img" bs=1 seek=$((3000 * 512 + 300)) conv=notrunc 2>/dev/null
    cp "$RUN/disk9.img" "$RUN/disk9.orig"
    # The limit keeps a read in progress while the guest unbinds the driver.
    DEV="$DEV -drive file=$RUN/disk9.img,format=raw,if=none,readonly=on,id=sd9"
    DEV="$DEV,throttling.iops-total=20"
    DEV="$DEV -device scsi-hd,drive=sd9,bus=scsi0.0,scsi-id=0,lun=0"
    DEV="$DEV,vendor=UDI-X,product=MKVIOSCSI,ver=1.0,serial=MKSCSI9"
  fi ;;
esac
if [ "$SET" = usb-net ] || [ "$SET" = usb-rndis ]; then
  # The guest selects this test by the NEC controller's PCI ID. QEMU
  # uses 40 for the first octet in its CDC string and the given MAC for RNDIS.
  case $SET in
    usb-net) protocol=CDC-ECM; first=40 ;;
    usb-rndis) protocol=RNDIS; first=52 ;;
  esac
  DEV="-device nec-usb-xhci,id=hc -netdev user,id=n1"
  DEV="$DEV -device usb-net,bus=hc.0,netdev=n1,mac=52:54:00:55:44:58"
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
expected=$SUCCESS
guest=0
case $SET in
  vioscsi-badimage|vioscsi-nodisk)
    guest=1
    case $QEMU in
      qemu-system-x86_64) expected=3 ;;  # isa-debug-exit
      qemu-system-riscv64) expected=1 ;; # virt test device
    esac
    n=$(grep -c '^FAIL' "$RUN/boot.log" || true)
    [ "$n" = 1 ] || { echo "FAIL: expected one guest failure, saw $n"; rc=1; } ;;
  *) if grep -q '^FAIL' "$RUN/boot.log"; then rc=1; fi ;;
esac
# PSCI power-off always exits QEMU with zero. Require the guest status too.
if [ "$QEMU" = qemu-system-aarch64 ]; then
  [ "$(tail -n 1 "$RUN/boot.log" | tr -d '\r')" = "MK EXIT: $guest" ] ||
    { echo "FAIL: missing Arm64 exit status $guest"; rc=1; }
fi
[ "$QRC" = "$expected" ] || { echo "FAIL: QEMU exit $QRC (expected $expected)"; rc=1; }

# A passing I/O result must come through the expected driver stack.
bindings() {
  count=$(grep -Ec "^udi: bound $1 +#[0-9]+" "$RUN/boot.log" || true)
  [ "$count" = "$2" ] || { echo "FAIL: $count of $2 expected bindings for $1"; rc=1; }
}
if [ "$SET" = ramdisk ]; then
  bindings ramdisk 1
  bindings blkpart 4
  bindings blkmap 4
  tr -d '\r' < "$RUN/boot.log" | grep -qx "MK RAMDISK RESULT: 6 passed, 0 failed" ||
    { echo "FAIL: no passing RAM disk result"; rc=1; }
  [ "$rc" = 0 ] && echo "RUN-QEMU ramdisk: PASS" || echo "RUN-QEMU ramdisk: FAIL"
  exit "$rc"
fi
if [ "$SET" = sdcard ]; then
  tr -d '\r' < "$RUN/boot.log" | grep -qx "MK SDCARD RESULT: 8 passed, 0 failed" ||
    { echo "FAIL: no passing SD card result"; rc=1; }
  for driver in sdhci sdmmc blkpart blkmap; do bindings "$driver" 2; done
  for t in SDSC SDHC; do
    n=$(grep -c "^PASS: $t[ :]" "$RUN/boot.log" || true)
    [ "$n" = 4 ] || { echo "FAIL: $t passed $n of 4 checks"; rc=1; }
  done
  for c in $SDCARDS; do
    t=${c%:*}
    python3 -I "$HERE/sparse_image.py" check "$RUN/sd$t.img" sd "$t:512:${c#*:}" || rc=1
  done
  [ "$rc" = 0 ] && echo "RUN-QEMU sdcard: PASS" || echo "RUN-QEMU sdcard: FAIL"
  exit "$rc"
fi
case $SET in partitions|gpt-backup)
  tr -d '\r' < "$RUN/boot.log" > "$RUN/log"
  grep -qx "MK PARTITIONS RESULT: 20 passed, 0 failed" "$RUN/log" ||
    { echo "FAIL: no passing partition result"; rc=1; }
  for driver in vioblk udi_sd blkpart; do bindings "$driver" 2; done
  bindings blkmap 9
  for t in 7 8; do
    # two checks for the whole disk and for each partition
    [ $t = 7 ] && want=10 || want=8
    n=$(grep -c "^PASS: partition disk $t start " "$RUN/log" || true)
    [ "$n" = $want ] || { echo "FAIL: disk $t passed $n of $want checks"; rc=1; }
    crc=$(python3 -I "$HERE/partition_image.py" crc "$RUN/disk$t.orig")
    grep -qx "mk: partition disk $t crc32 $crc" "$RUN/log" ||
      { echo "FAIL: the guest did not read disk $t as written (crc32 $crc)"; rc=1; }
    cmp "$RUN/disk$t.orig" "$RUN/disk$t.img" || { echo "FAIL: disk$t.img changed"; rc=1; }
  done
  # udi_blkpart says which GPT it took
  [ "$SET" = partitions ] && want=0 || want=1
  for msg in "primary GPT: header CRC mismatch" "using the backup GPT"; do
    n=$(grep -c "^udi_blkpart: .*: $msg" "$RUN/log" || true)
    [ "$n" = $want ] || { echo "FAIL: \"$msg\" logged $n times, expected $want"; rc=1; }
  done
  [ "$rc" = 0 ] && echo "RUN-QEMU $SET: PASS (both read-only disks unchanged)" ||
    echo "RUN-QEMU $SET: FAIL"
  exit "$rc" ;;
esac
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
if [ "$SET" = ata ]; then
  tr -d '\r' < "$RUN/boot.log" > "$RUN/log"
  grep -qx "MK ATA RESULT: 16 passed, 0 failed" "$RUN/log" ||
    { echo "FAIL: no passing ATA result"; rc=1; }
  for d in "disk 1" "disk 2" "CD 3"; do
    n=$(grep -c "^PASS: ATA $d: " "$RUN/log" || true)
    [ "$n" = 5 ] || { echo "FAIL: ATA $d passed $n of 5 checks"; rc=1; }
  done
  bindings udi_ata 1
  for driver in scsimap scsimap_cd; do bindings "$driver" 2; done
  for msg in "ata: 8086:7010 .* primary legacy, secondary legacy, bus master IDE DMA" \
      "ata: 4 devices, interrupts, read-only" "ata0.0: 4099 sectors, .*DMA" \
      "ata0.1: 268439555 sectors, LBA48, .*DMA"; do
    grep -q "^$msg" "$RUN/log" || { echo "FAIL: no \"$msg\" in the log"; rc=1; }
  done
  for c in $ATADISKS; do
    python3 -I "$HERE/sparse_image.py" check "$RUN/ata${c%%:*}.img" ata "$c" || rc=1
  done
  [ "$rc" = 0 ] && echo "RUN-QEMU ata: PASS (no disk or CD image changed)" ||
    echo "RUN-QEMU ata: FAIL"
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
if [ "$SET" = hda ]; then
  tr -d '\r' < "$RUN/boot.log" | grep -qx "MK HDA RESULT: 7 passed, 0 failed" ||
    { echo "FAIL: no passing HD Audio result"; rc=1; }
  for driver in udi_hda audiomap; do bindings "$driver" 1; done
  n=$(grep -c "^PASS: hda play .* [1-9][0-9]* interrupts" "$RUN/boot.log" || true)
  [ "$n" = 4 ] || { echo "FAIL: $n of 4 streams played"; rc=1; }
  python3 -I "$HERE/hda_wave.py" "$RUN/hda.wav" || { echo "FAIL: hda.wav is not what the guest played"; rc=1; }
  [ "$rc" = 0 ] && echo "RUN-QEMU hda: PASS" || echo "RUN-QEMU hda: FAIL"
  exit "$rc"
fi
case $SET in vioscsi*)
  tr -d '\r' < "$RUN/boot.log" > "$RUN/log"
  want() { grep -Eq "$1" "$RUN/log" || { echo "FAIL: no $2"; rc=1; }; }
  if [ "$SET" = vioscsi ]; then
    want "^MK VIOSCSI RESULT: 7 passed, 0 failed\$" "passing vioscsi result"
    n=$(grep -c "^PASS: vioscsi " "$RUN/log" || true)
    [ "$n" = 7 ] || { echo "FAIL: $n of 7 vioscsi checks passed"; rc=1; }
    bindings vioscsi 1
    bindings scsimap 1
    want "^PASS: vioscsi all 4096 blocks verified" "complete read of the disk"
    want "^PASS: vioscsi IRQ [0-9]+ delivered [1-9][0-9]* interrupts" "vioscsi interrupt"
    want "^vioscsi: unbind waits for a command\$" "unbind during a command"
    want "^vioscsi: unbound " "driver unbind"
  else
    # The guest has to notice: only its own failure, for this reason, will do.
    if [ "$SET" = vioscsi-badimage ]; then
      want "^vioscsi: 1af4:1048, modern\$" "modern virtio SCSI device"
      want "^FAIL: vioscsi read LBA .* bad block 3000\$" "report of the bad sector"
      want "^MK VIOSCSI RESULT: 1 passed, 1 failed\$" "failing vioscsi result"
    else
      want "^vioscsi: no disk at target 0 LUN 0\$" "report from the driver"
      want "^FAIL: vioscsi: 0 unit\(s\), ready 0, expected one disk\$" "missing disk"
      want "^MK VIOSCSI RESULT: 0 passed, 1 failed\$" "failing vioscsi result"
    fi
  fi
  if [ "$SET" != vioscsi-nodisk ]; then
    cmp "$RUN/disk9.orig" "$RUN/disk9.img" || { echo "FAIL: disk9.img changed"; rc=1; }
  fi
  [ "$rc" = 0 ] && echo "RUN-QEMU $SET: PASS" || echo "RUN-QEMU $SET: FAIL"
  exit "$rc" ;;
esac
if [ "$SET" = usb-net ] || [ "$SET" = usb-rndis ]; then
  want() { tr -d '\r' < "$RUN/boot.log" | grep -Eq "$1" || { echo "FAIL: no $2"; rc=1; }; }
  rounds=$(grep -c '^mk: UDI heap .* after stress round ' "$RUN/boot.log" || true)
  [ "$rounds" -gt 0 ] || { echo "FAIL: no stress round"; rc=1; }
  want "^MK USBNET RESULT: $((rounds + 4)) passed, 0 failed\$" "passing USB Ethernet result"
  for d in udi_xhci udi_usbd udi_cdce netmap; do
    bindings "$d" 1
  done
  want "^cdce: $protocol function" "$protocol function"
  want "^nic 0 \(udi_cdce\): link up, MAC $first:54:00:55:44:58\$" "MAC address from the device"
  want "^PASS: nic 0 \(udi_cdce\): ARP \+ ICMP" "ARP and ICMP exchange"
  want "^PASS: USB nic 0: 63-1514 byte frames" "frame length check"
  want "^PASS: USB IRQ [0-9]+ delivered [1-9][0-9]* interrupts" "USB interrupt"
  n=$(grep -c "^PASS: nic 0 (udi_cdce) stress: 100/100" "$RUN/boot.log" || true)
  [ "$n" = "$rounds" ] || { echo "FAIL: $n of $rounds stress rounds passed"; rc=1; }
  [ "$rc" = 0 ] && echo "RUN-QEMU $SET: PASS ($protocol)" || echo "RUN-QEMU $SET: FAIL"
  exit "$rc"
fi
grep -Eq "^MK RESULT: [1-9][0-9]* passed, 0 failed" "$RUN/boot.log" || { echo "FAIL: kernel reported failures"; rc=1; }
n=$(grep -c "^PASS: disk .*written, read back" "$RUN/boot.log" || true)
[ "$n" = $NDISK ] || { echo "FAIL: $n of $NDISK disks passed the write test"; rc=1; }
n=$(grep -c "^PASS: nic .*ARP + ICMP" "$RUN/boot.log" || true)
[ "$n" = $NNIC ] || { echo "FAIL: $n of $NNIC NICs exchanged packets"; rc=1; }
if [ "${MK_ARCH:-x86_64}" != x86_64 ]; then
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
