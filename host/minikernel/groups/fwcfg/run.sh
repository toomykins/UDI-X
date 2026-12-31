# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The device is part of every board here, and vmcoreinfo and vmgenid add files
# to it. QEMU has vmgenid for x86 only. ../fwcfg-move/run.sh sets MOVE and
# sources this.
MOVE=${MOVE:-}
DRIVE=../fwcfg/drive.py
GUID=3d1f6b2a-90c4-4e57-8a11-c2d3e4f50617
LONG=0123456789abcdef0123456789abcdef012345678
TRACE="-trace memory_region_ops_read -trace memory_region_ops_write -D qemu.log"
DEV="-fw_cfg name=opt/org.udi-x/one,string=Z"
DEV="$DEV -fw_cfg name=opt/org.udi-x/$LONG,string=long"
DEV="$DEV -fw_cfg name=opt/org.udi-x/pattern,file=pattern.bin"
DEV="$DEV -fw_cfg name=opt/org.udi-x/big,file=big.bin"
DEV="$DEV $TRACE"
if [ "$VARIANT" = nodma ]; then
  # On x86 QEMU loads this kernel with DMA, except on old boards. Those have
  # room for 16 files.
  [ "$ARCH" != x86_64 ] || {
    MACHINE=pc-i440fx-2.4
    DEV="$DEV -global fw_cfg_io.x-file-slots=32"
  }
  # Neither vmcoreinfo nor vmgenid works without DMA.
  DEV="$DEV -global fw_cfg_io.dma_enabled=off -global fw_cfg_mem.dma_enabled=off"
else
  DEV="$DEV -device vmcoreinfo"
  [ "$ARCH" != x86_64 ] || DEV="$DEV -device vmgenid,guid=$GUID"
fi
[ "$VARIANT" != damaged ] || GUEST_FAILS=1

prepare() {
  pattern 11 100000 > "$RUN/pattern.bin"
  truncate -s 4M "$RUN/big.bin"
  [ "$VARIANT" != damaged ] ||
    printf '\377\000\377' | dd of="$RUN/pattern.bin" bs=1 seek=70000 conv=notrunc 2>/dev/null
}

verify() {
  children=2 extra=", vmcoreinfo" how="DMA"
  case $ARCH$VARIANT in
    *nodma) children=1 extra= how="no DMA" ;;
    x86_64*) children=3 extra=", vmcoreinfo, vmgenid" ;;
  esac
  bindings udi_fwcfg 1
  bindings giomap $children
  case $ARCH in
    x86_64)
      where="I/O ports"
      want "^isa 5145:0002 reg0 io 510\+c\$" "declaration of the device"
      # Nothing answers at the second one.
      want "^udi_fwcfg: status 0, signature ffffffff\$" "refusal of an absent device" ;;
    arm64)
      where="memory-mapped"
      want "^plat fw-cfg@9020000 qemu,fw-cfg-mmio reg0 9020000\+18\$" "device in the device tree" ;;
    rv64)
      where="memory-mapped"
      want "^plat fw-cfg@10100000 qemu,fw-cfg-mmio reg0 10100000\+18\$" "device in the device tree" ;;
  esac
  want "^udi_fwcfg: $where, $how, [0-9]+ files$extra\$" "report of the driver"
  reject "memory lost" "loss of memory"
  # The registers that one read of 10000 bytes at offset 0 has used, between
  # the marks of drive.py
  sel=$(accesses write 'fwcfg(\.ctl)?' 2) data=$(accesses read 'fwcfg(\.data)?' 1)
  dma=$(accesses write 'fwcfg\.dma' 4)
  case $VARIANT in
    nodma) used="1 10000 0" ;;
    # a read, then twice a skip and a read, with two writes for each
    *) used="0 0 10" ;;
  esac
  [ "$sel $data $dma" = "$used" ] ||
    fail "$sel selector, $data data and $dma DMA accesses, not $used"
  case $ARCH$VARIANT$MOVE in
    *nodma) result 7 ;;
    *damaged) want "^FAIL: fwcfg pattern: byte 70000 is ff, " "report of the damage"; result 1 ;;
    x86_64move) result 5 ;;
    *move) result 4 ;;
    x86_64) result 11 ;;
    *) result 10 ;;
  esac
}

# accesses read|write <region> <size>
accesses() {
  grep -Ec "memory_region_ops_$1 .* size $3 name '$2'\$" "$RUN/registers.log" || true
}
