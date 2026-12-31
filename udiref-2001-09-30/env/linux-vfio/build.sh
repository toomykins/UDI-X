#!/bin/sh
# Copyright (c) 2026 the UDI-X port authors.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions
# are met:
# 1. Redistributions of source code must retain the above copyright
#    notice, this list of conditions and the following disclaimer.
# 2. Redistributions in binary form must reproduce the above copyright
#    notice, this list of conditions and the following disclaimer in the
#    documentation and/or other materials provided with the distribution.
# 3. Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE AUTHORS ``AS IS'' AND ANY EXPRESS OR
# IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
# WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED.  IN NO EVENT SHALL THE AUTHORS BE LIABLE FOR ANY DIRECT,
# INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
# (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
# HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
# STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
# IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
#
# env/linux-vfio/build.sh <x86_64|i686> <nic|ne2k|rtl8168>
#
# Build a Linux host with one freestanding UDI NIC driver.
# Profiles cover the DEC 21143 (shrkudi), RTL8029 (Acess2 NE2000)
# and RTL8168. The Tulip mock requires x86_64.
#
# Output: build/lvx-<tgt>-<prof>/udi-lvx (override: LVX_OUT=<dir>).
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
T=$(cd "$HERE/../.." && pwd)
TGT=${1:-x86_64}
PROF=${2:-nic}
case $TGT in
  x86_64) ARCH="-m64 -fPIE -mno-red-zone"; LARCH="-m64 -pie" ;;
  i686)   ARCH="-m32 -march=i686 -fno-pie"; LARCH="-m32 -no-pie" ;;
  *) echo "bad target $TGT (x86_64|i686)"; exit 2 ;;
esac
case $PROF in
  nic|ne2k|rtl8168) ;;
  *) echo "bad profile $PROF (nic|ne2k|rtl8168)"; exit 2 ;;
esac
OUT=${LVX_OUT:-$T/../build/lvx-$TGT-$PROF}
mkdir -p "$OUT/obj"
rm -f "$OUT"/obj/*.o "$OUT"/ne2000_*.o "$OUT/udi-lvx"
: > "$OUT/errors.log"
CC=${UDI_CC:-gcc}

# 1. Build freestanding modules. Only management needs env/common.
FREE="-ffreestanding -fno-builtin -nostdinc -isystem $($CC $ARCH -print-file-name=include)"
CFLAGS="$ARCH $FREE -O2 -g -Wall -Wno-unused -DSTATIC=static -DUDI_VERSION=0x101 -fno-common ${LVX_CFLAGS_EXTRA:-}"
portable() { o=$1; s=$2; shift 2
  $CC $CFLAGS -I"$T/pub_include" "$@" -c -o "$OUT/obj/$o.o" "$s"
}
case $PROF in
  nic) D=$T/driver/shrkudi; DRIVER=shrkudi ;;
  ne2k) D=$T/../third_party/acess2/UDI/drivers/net_ne2000; DRIVER=ne2k ;;
  rtl8168) D=$T/../drivers/udi_rtl8168; DRIVER=rtl8168 ;;
esac
DRV=$D/udiprops.txt:${DRIVER}_init_info

# A downstream integration can supply prebuilt objects for a binary
# portability test. The default build requires no other host.
if [ -n "${LVX_OBJECT_BUILD:-}" ]; then
  UDI_OUT="$OUT/source" \
    "$LVX_OBJECT_BUILD" "$TGT" "$PROF"
  for o in drv_$DRIVER meta_mgmt meta_nic meta_gio meta_bridge; do
    cp "$OUT/source/$o.o" "$OUT/obj/$o.o"
  done
else
  portable meta_mgmt   "$T/meta/mgmt/udi_mgmt.c" -I"$T/env/common" -DUDI_MGMT_VERSION=0x101
  portable meta_gio    "$T/meta/gio/udi_gio.c" -I"$T/meta/gio" -Dudi_meta_info=udi_gio_meta_info -DUDI_GIO_VERSION=0x101
  portable meta_bridge "$T/meta/bridge/udi_bridge.c" -Dudi_meta_info=udi_bridge_meta_info -DUDI_PHYSIO_VERSION=0x101
  portable meta_nic    "$T/meta/network/udi_nic.c" -I"$T/meta/network" -Dudi_meta_info=udi_nic_meta_info -DUDI_NIC_VERSION=0x101

  case $PROF in
    nic)
      portable drv_shrkudi "$D/shrkudi.c" -std=c90 -I"$D" -Dudi_init_info=shrkudi_init_info \
        -DUDI_NIC_VERSION=0x101 -DUDI_PHYSIO_VERSION=0x101 -DUDI_PCI_VERSION=0x101 \
        -DSHRK_NIC_META=1 -DSHRK_GIO_META=2 -DSHRK_BUS_META=3 -DSHRK_RX_REGION=1 ;;
    ne2k)
      for f in ne2000_core ne2000_rx ne2000_tx; do
        $CC $CFLAGS -I"$T/pub_include" -std=gnu89 -I"$D" -Dudi_init_info=ne2k_init_info \
          -c -o "$OUT/$f.o" "$D/$f.c"
      done
      $CC $ARCH -nostdlib -r -o "$OUT/obj/drv_ne2k.o" "$OUT"/ne2000_*.o ;;
    rtl8168)
      portable drv_rtl8168 "$D/rtl8168.c" -std=c90 -I"$D" -Dudi_init_info=rtl8168_init_info ${RTL8168_DEFS:-} ;;
  esac
  objcopy -G "${DRIVER}_init_info" "$OUT/obj/drv_$DRIVER.o"
fi
(cd "$OUT/obj" && sha256sum drv_*.o meta_*.o) > "$OUT/build-ids.txt"

# 2. Build the environment with the host's private headers.
INC="-I$HERE -I$T/env/common -I$T/pub_include"
rc=0
cc1() { o=$1; s=$2; shift 2
  if ! $CC $CFLAGS $INC "$@" -c -o "$OUT/obj/$o.o" "$s" 2>>"$OUT/errors.log"; then
    rc=1; echo "FAIL $s" >> "$OUT/errors.log"; fi; }
for f in "$T"/env/common/*.c; do
  b=$(basename "$f" .c); [ "$b" = mkpop ] && continue
  cc1 env_$b "$f" -std=c90 -Dudi_init_info=udi_env_init_info
done
for f in lvx_env lvx_pio lvx_dma; do cc1 $f "$HERE/$f.c" -std=c90 -pedantic; done
cc1 lvx_bridge "$HERE/lvx_bridge.c" -std=c90 -pedantic -I"$T/mapper/common/bridge" \
    -DUDI_PHYSIO_VERSION=0x101 -DUDI_PCI_VERSION=0x101
cc1 map_bridge "$T/mapper/common/bridge/udi_bridge.c" -I"$T/mapper/common/bridge" \
    -Dudi_init_info=bridge_mapper_init_info -DBRIDGE_MAPPER_BRIDGE_META=1 \
    -DUDI_PHYSIO_VERSION=0x101 -DUDI_PCI_VERSION=0x101
cc1 map_netmap "$T/mapper/linux-vfio/net/netmap_lvx.c" -std=c90 -DKERNEL \
    -I"$T/mapper/linux-vfio/net" -I"$T/mapper/common/net" \
    -Dudi_init_info=netmap_init_info -DNSRMAP_CTRL_IDX=1 -DNSRMAP_TX_IDX=2 -DNSRMAP_RX_IDX=3 \
    -DNSRMAP_GIO_TX_CLIENT_IDX=4 -DNSRMAP_GIO_TX_PROV_IDX=5 -DNSRMAP_NIC_META=1 \
    -DNSRMAP_GIO_META=2 -DNSRMAP_TX_REG_IDX=1 -DNSR_LINKUP_SECS=0 -DNSR_LINKUP_NSECS=0 \
    -DTX_TIMER_REMV=1

# 3. Generate the same static table format as the minikernel.
python3 -I "$T/../tools/gen_sprops.py" --target lvx -o "$OUT/lvx_modules.c" \
  "$HERE/udiprops.txt:udi_meta_info" \
  "$T/meta/bridge/udiprops.txt:udi_bridge_meta_info" \
  "$T/meta/gio/udiprops.txt:udi_gio_meta_info" \
  "$T/meta/network/udiprops.txt:udi_nic_meta_info" \
  "$T/mapper/common/bridge/udiprops.txt:bridge_mapper_init_info" \
  "$T/mapper/linux-vfio/net/udiprops.txt:netmap_init_info" \
  "$DRV" || rc=1

# 4. The process glue: C99/POSIX, hosted.
GFLAGS="$ARCH -O2 -g -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -std=gnu11 -D_FILE_OFFSET_BITS=64 -I$HERE"
# i686 on an x86_64 host without linux-libc-dev:i386: the x86 <asm/...>
# headers serve both (they test __i386__), so use the native ones.
if [ "$TGT" = i686 ] && ! echo '#include <asm/socket.h>' | $CC -m32 -E - >/dev/null 2>&1; then
  GFLAGS="$GFLAGS -idirafter /usr/include/$($CC -print-multiarch)"
fi
gcc1() { o=$1; s=$2; shift 2
  if ! $CC $GFLAGS "$@" -c -o "$OUT/obj/$o.o" "$s" 2>>"$OUT/errors.log"; then
    rc=1; echo "FAIL $s" >> "$OUT/errors.log"; fi; }
MOCKDEF=
for f in lvx_loop lvx_vfio lvx_tap lvx_main; do gcc1 $f "$HERE/$f.c"; done
gcc1 lvx_modules "$OUT/lvx_modules.c"
# The Tulip model uses x86_64 register state for MMIO.
H=$T/../tests/models
gcc1 model_ne2k "$H/ne2k.c" -I"$H" -Wno-extra
gcc1 model_rtl8168 "$H/rtl8168.c" -I"$H" -Wno-extra
if [ "$TGT" = x86_64 ]; then
  gcc1 model_tulip "$H/tulip.c" -I"$H" -Wno-extra
else
  MOCKDEF=-DLVX_NO_TULIP
fi
gcc1 lvx_mock "$HERE/lvx_mock.c" -I"$H" $MOCKDEF

if [ $rc = 0 ]; then
  $CC $LARCH -o "$OUT/udi-lvx" "$OUT"/obj/*.o 2>>"$OUT/errors.log" || rc=1
fi
[ -s "$OUT/errors.log" ] && grep -E "error|warning|FAIL" "$OUT/errors.log" | head -40
echo "target=$TGT profile=$PROF rc=$rc out=$OUT"
exit $rc
