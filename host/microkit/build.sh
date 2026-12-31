#!/bin/sh
# SPDX-License-Identifier: BSD-3-Clause
# Copyright (c) 2026 the UDI-X port authors.

# host/microkit/build.sh GROUP CONFIG OUTPUT_DIRECTORY [FAULT]
#
# Builds the image of groups/GROUP for a kernel of the Microkit SDK (CONFIG: debug or
# release). MICROKIT_SDK is the SDK's directory. run.py calls this script. FAULT
# breaks something on purpose, see groups/GROUP/test.py.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
R=$(cd "$HERE/../.." && pwd)
T=$R/udiref-2001-09-30
VERSION=2.4.0
[ $# -ge 3 ] || { echo "usage: build.sh GROUP CONFIG OUTPUT_DIRECTORY [FAULT]" >&2; exit 2; }
G=$HERE/groups/$1 CONFIG=$2 OUT=$3 FAULT=$4
[ -f "$G/build.sh" ] || { echo "build.sh: there is no group $1" >&2; exit 2; }

if [ -z "$MICROKIT_SDK" ] || [ "$(cat "$MICROKIT_SDK/VERSION" 2>/dev/null)" != $VERSION ]; then
  echo "host/microkit needs the Microkit SDK $VERSION, which is not part of UDI-X." >&2
  if [ -z "$MICROKIT_SDK" ]; then echo "MICROKIT_SDK is not set." >&2
  else echo "MICROKIT_SDK is $MICROKIT_SDK, and that is not it." >&2; fi
  echo "See host/microkit/README.md for how to get it." >&2
  exit 2
fi
BOARD=$(sed -n 's/^board = "\(.*\)"$/\1/p' "$G/board.toml")
KIT=$MICROKIT_SDK/board/$BOARD/$CONFIG
[ -f "$KIT/lib/libmicrokit.a" ] ||
  { echo "build.sh: the SDK has no $CONFIG kernel for $BOARD" >&2; exit 2; }

CROSS=${CROSS_COMPILE:-aarch64-linux-gnu-}
command -v "${CROSS}gcc" >/dev/null || { echo "build.sh: ${CROSS}gcc is not installed" >&2; exit 2; }
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
rm -rf "$OUT/o"
rm -f "$OUT"/*.elf "$OUT/image.bin"
mkdir "$OUT/o"

# No floating point: osdep/switch.S does not save its registers.
CFLAGS="-march=armv8-a -mgeneral-regs-only -mstrict-align -mno-outline-atomics -fno-pie
  -fno-stack-protector -ffreestanding -fno-builtin -nostdinc
  -isystem $("${CROSS}gcc" -print-file-name=include) -fno-tree-loop-distribute-patterns
  -O2 -g -Wall -Werror -fno-common"
[ -z "$FAULT" ] || CFLAGS="$CFLAGS -DFAULT_$(echo "$FAULT" | tr a-z A-Z)"
# What every PD has, and what a PD with a second stack (osdep/loop.c) also has
PLAIN="$HERE/osdep/log.c $HERE/osdep/time.c $HERE/osdep/mem.c"
LOOP="$HERE/osdep/loop.c $HERE/osdep/switch.S $HERE/osdep/restart.c"
PROGRAMS=

# object PD NAME SOURCE [FLAGS...]
object() { pd=$1 name=$2 source=$3; shift 3
  "${CROSS}gcc" $CFLAGS "$@" -c -o "$OUT/o/$pd+$name.o" "$source"; }
link() {
  "${CROSS}ld" -o "$OUT/$1.elf" "$OUT/o/$1+"*.o -L"$KIT/lib" -lmicrokit -T microkit.ld \
    -z noexecstack -z max-page-size=0x1000
  PROGRAMS="$PROGRAMS $1"; }

# program PD "SOURCES" [FLAGS...]: a PD without UDI
program() { P=$1 sources=$2; shift 2
  for s in $sources $PLAIN; do
    object "$P" "$(basename "${s%.*}")" "$s" -std=gnu99 -Wextra "-I$HERE/osdep" "-I$KIT/include" "$@"
  done
  link "$P"; }

# cc PD NAME SOURCE [FLAGS...]: an object of a PD with UDI. It sees the environment.
UDI="-DSTATIC=static -DUDI_VERSION=0x101 -I$T/pub_include"
cc() { P=$1 N=$2 S=$3; shift 3
  object "$P" "$N" "$S" $UDI -Wno-unused "-I$HERE/osdep" "-I$R/host/minikernel/osdep" \
    "-I$T/env/common" "$@"; }
# driver PD NAME "SOURCES" [FLAGS...]: strict C90, and it sees only the public headers
driver() { P=$1 N=$2 sources=$3; shift 3
  parts=
  for s in $sources; do
    object "part" "${N}_$(basename "$s" .c)" "$s" $UDI -std=c90 -pedantic -Wextra \
      "-Dudi_init_info=${N}_init_info" "$@"
    parts="$parts $OUT/o/part+${N}_$(basename "$s" .c).o"
  done
  "${CROSS}ld" -r -o "$OUT/o/$P+drv_$N.o" $parts
  "${CROSS}objcopy" -G "${N}_init_info" "$OUT/o/$P+drv_$N.o"; }

# environment PD MODULE...: the environment, the platform bus, and the table of
# modules (property file:symbol; interfaces, then clients, then drivers)
environment() { E=$1; shift
  BUS=$T/mapper/common/platform
  PLATFORM="-I$BUS -I$T/meta/platform -DUDI_PHYSIO_VERSION=0x101"
  for s in "$T"/env/common/*.c; do
    b=$(basename "$s" .c)
    [ "$b" = mkpop ] || cc "$E" "env_$b" "$s" -Dudi_init_info=udi_env_init_info
  done
  cc "$E" meta_mgmt "$T/meta/mgmt/udi_mgmt.c" -DUDI_MGMT_VERSION=0x101
  cc "$E" meta_bridge "$T/meta/bridge/udi_bridge.c" -Dudi_meta_info=udi_bridge_meta_info \
    -DUDI_PHYSIO_VERSION=0x101
  cc "$E" bus "$T/mapper/common/bridge/udi_bridge.c" $PLATFORM "-I$T/mapper/common/bridge" \
    -Dudi_init_info=platmap_init_info -DBRIDGE_MAPPER_BRIDGE_META=1 -DBRIDGE_MAPPER_PLATFORM=1 \
    -DUDI_PCI_VERSION=0x101
  for s in fdt plat_dt plat_fb; do cc "$E" "$s" "$BUS/$s.c" -std=c90 -pedantic $PLATFORM; done
  cc "$E" osdep "$HERE/osdep/osdep.c" -std=c90 -pedantic -Wextra
  cc "$E" physio "$HERE/osdep/physio.c" -std=c90 -pedantic -Wextra $PLATFORM
  VFIO=$T/env/linux-vfio
  cc "$E" dma "$HERE/osdep/dma.c" -std=c90 -pedantic -Wextra "-I$VFIO"
  # The Linux host's allocator, with our names for what it calls
  cc "$E" lvx_dma "$VFIO/lvx_dma.c" -std=c90 -pedantic -Wextra -Dlvx_mem_alloc=osdep_mem_alloc \
    -Dlvx_mem_free=osdep_mem_free -Dlvx_printf=osdep_printf -Dlvx_assert_fail=osdep_assert_fail
  cc "$E" board "$OUT/${E}_board.c" -std=c90 -pedantic
  python3 -I "$R/tools/gen_sprops.py" --target mk -o "$OUT/${E}_modules.c" \
    "$R/host/minikernel/osdep/udiprops.txt:udi_meta_info" \
    "$T/meta/bridge/udiprops.txt:udi_bridge_meta_info" "$@" "$BUS/udiprops.txt:platmap_init_info"
  cc "$E" modules "$OUT/${E}_modules.c"
  program "$E" "$LOOP"; }

# twin PD OTHER: the program of PD again, with the registers and interrupts of OTHER
twin() {
  for f in "$OUT/o/$1+"*.o; do cp "$f" "$OUT/o/$2+${f##*+}"; done
  cc "$2" board "$OUT/$2_board.c" -std=c90 -pedantic
  link "$2"; }

case $FAULT in irq) set -- --wrong-irq ;; *) set -- ;; esac
python3 -I "$HERE/tools/gen_microkit.py" "$G/board.toml" "$OUT" "$@"
. "$G/build.sh"
"$MICROKIT_SDK/bin/microkit" "$OUT/system.xml" --search-path "$OUT" --board "$BOARD" \
  --config "$CONFIG" -o "$OUT/image.bin" -r "$OUT/report.txt" > "$OUT/microkit.log" 2>&1 ||
  { cat "$OUT/microkit.log" >&2; exit 1; }
"${CROSS}size" $(for p in $PROGRAMS; do echo "$OUT/$p.elf"; done) > "$OUT/size.txt"
