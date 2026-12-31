# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.
#
# The plain boot has a writable module and an "unarmed" one with labels, whose
# file QEMU opens read-only. The variants have the first one only.
ONE="-object memory-backend-file,id=rw,mem-path=rw.img,size=2M,share=on"
ONE="$ONE -device nvdimm,id=nvdimm0,memdev=rw"
TWO="-object memory-backend-file,id=ro,mem-path=ro.img,size=1M,share=on,readonly=on"
TWO="$TWO -device nvdimm,id=nvdimm1,memdev=ro,unarmed=on,label-size=128K"
modules=1 caps=0
[ -n "$VARIANT" ] || modules=2
if [ "$ARCH" = arm64 ]; then
  # QEMU has memory devices on this board only with firmware. An empty file will
  # do, as the loader device starts the kernel instead.
  FW="-bios none.bin -device loader,file=$IMAGE,cpu-num=0"
  # Two slots do not fit into 32 address bits. Everything else has to stay there.
  [ "$modules" = 1 ] || MACHINE=virt,gic-version=2,highmem-ecam=off,highmem-mmio=off
  MACHINE=$MACHINE,nvdimm=on
elif [ "$VARIANT" = single ] || [ "$VARIANT" = deferred ]; then
  FW= caps=2
  MACHINE=pc,nvdimm=on,nvdimm-persistence=mem-ctrl
else
  FW= caps=3
  MACHINE=q35,nvdimm=on,nvdimm-persistence=cpu
fi
DEV="$FW -m 256M,slots=$modules,maxmem=512M $ONE"
[ "$modules" = 1 ] || DEV="$DEV $TWO"
DRIVE=drive.py

prepare() {
  truncate -s 4096 "$RUN/none.bin"
  pattern 1 2097152 > "$RUN/rw.img"
  pattern 2 1048576 > "$RUN/ro.img"
  keep "$RUN/rw.img"
  keep "$RUN/ro.img"
}

verify() {
  unchanged "$RUN/ro.img"
  if [ "$VARIANT" = bad-table ] || [ "$VARIANT" = unusable ]; then
    bindings nvdimm 0
    case $VARIANT:$ARCH in
      bad-table:*) why="bad checksum" ;;
      *:x86_64) why="range 2 is not used: the firmware could not map it" ;;
      *) why="range 2 is not used: its register set is somewhere else" ;;
    esac
    count "^nvdimm: $why\$" 5 "refusals with the right reason"
    unchanged "$RUN/rw.img"
    result 2
    return
  fi
  bindings nvdimm 1
  bindings pmblk "$modules"
  want "^nvdimm: $modules persistent ranges, platform capabilities $caps\$" "capabilities"
  # bound once at the start and four times by reload()
  count "^nvdimm: range [0-9]+: .*, read-only\$" $((5 * (modules - 1))) "read-only ranges"
  cmp "$RUN/expected.img" "$RUN/rw.img" || fail "rw.img at the end"
  passes=$((9 + modules))
  [ "$VARIANT" != deferred ] || passes=$((passes + 1))
  result $passes
}
