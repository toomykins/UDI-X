# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The five virtio devices of this group and of virtio-pcie, for their run.sh.
#   KIND       transitional, non-transitional or legacy-only
#   place <n>  prints the bus and slot of device n, 0 to 4
#
# Sizes and seeds are those of test.c.
BLK=2048 SCSI=3072 BAD=1500

# property <n> <type>: one -device argument
property() {
  case $KIND in
    legacy-only) echo "virtio-$2-pci,disable-modern=on,$(place "$1")" ;;
    *) echo "virtio-$2-pci-$KIND,$(place "$1")" ;;
  esac
}

# Flip a bit of one byte. damage <file> <offset>
damage() {
  python3 -I - "$1" "$2" <<'EOF'
import sys

with open(sys.argv[1], "r+b") as f:
    f.seek(int(sys.argv[2]))
    byte = f.read(1)[0]
    f.seek(-1, 1)
    f.write(bytes([byte ^ 1]))
EOF
}

devices() {
  # Disk 1 may be written. Reads of its sector $BAD fail. The limits keep a
  # read in progress while the guest unbinds the driver.
  DEV="-drive if=none,id=blk,format=raw,file.driver=blkdebug,file.image.driver=file"
  DEV="$DEV,file.image.filename=$RUN/disk1.img,file.inject-error.0.event=read_aio"
  DEV="$DEV,file.inject-error.0.sector=$BAD,throttling.iops-total=40"
  DEV="$DEV -device $(property 0 blk),drive=blk,serial=MKBLK1"
  net=
  [ "$VARIANT" != corrupt ] || net=,net=10.0.9.0/24	# nobody has the gateway's address
  DEV="$DEV -netdev user,id=net$net"
  DEV="$DEV -device $(property 1 net),netdev=net,mac=52:54:00:55:44:31,romfile="
  # After 40000 bytes the source is dry for an hour. With the faults it gives
  # a page every 0.3 s.
  limit=max-bytes=40000,period=3600000
  [ "$VARIANT" != faults ] || limit=max-bytes=4096,period=300
  DEV="$DEV -object rng-random,id=source,filename=$RUN/source.bin"
  DEV="$DEV -device $(property 2 rng),rng=source,$limit"
  DEV="$DEV -device $(property 3 scsi),id=scsi"
  DEV="$DEV -drive if=none,id=sd,format=raw,file=$RUN/disk9.img,readonly=on"
  DEV="$DEV,throttling.iops-total=40"
  DEV="$DEV -device scsi-hd,drive=sd,bus=scsi.0,vendor=UDI-X,product=MKVIOSCSI,ver=1.0"
  DEV="$DEV -device $(property 4 serial),id=serial"
  DEV="$DEV -chardev socket,id=port,path=port,server=on,wait=off"
  DEV="$DEV -device virtconsole,bus=serial.0,chardev=port"
}

prepare() {
  disk 1 $BLK
  disk 9 $SCSI
  # QEMU 8.2 hangs when it reads the end of this file.
  bytes=65536
  [ "$VARIANT" != faults ] || bytes=524288
  pattern 77 $bytes > "$RUN/source.bin"
  if [ "$VARIANT" = corrupt ]; then
    damage "$RUN/disk1.img" $((1000 * 512 + 300))
    damage "$RUN/disk9.img" $((2000 * 512 + 511))
    damage "$RUN/source.bin" 5000
  fi
  keep "$RUN/disk9.img"
}

# Every driver of a full run.
verify_all() {
  for d in vioblk vionet viorng vioscsi vioserial netmap rngmap serialmap; do
    bindings $d 1
  done
  bindings scsimap 2
  how=modern
  [ "$KIND" != transitional ] || how="transitional, driven as modern"
  count "^(vioblk|vionet|viorng|vioscsi|vioserial): 1af4:10[04][0-9a-f], $how\$" 5 \
    "drivers that found a $KIND device"
  for d in vioblk vionet viorng vioscsi vioserial; do
    want "^$d: unbound \([1-9][0-9]* interrupts\)\$" "unbind of $d after interrupts of its own"
  done
  want "^vioblk: request type 0 failed: status 1\$" "injected read error"
  unchanged "$RUN/disk9.img"
  # Sectors 100 to 103 were written, the others not.
  python3 -I "$HERE/disk_image.py" check "$RUN/disk1.img" 1 $BLK 0 || fail "disk1.img"
}
